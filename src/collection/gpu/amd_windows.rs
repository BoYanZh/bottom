//! Reads Radeon GPU temperatures from the Windows display driver's ADL2 API.
//!
//! The driver DLL is optional and loaded at runtime. Older Overdrive queries
//! return millidegrees Celsius, while PMLog returns degrees Celsius.

use std::{
    ffi::{c_int, c_void},
    sync::{Mutex, OnceLock},
};

use windows::{
    Win32::{
        Foundation::HMODULE,
        System::LibraryLoader::{GetProcAddress, LOAD_LIBRARY_SEARCH_SYSTEM32, LoadLibraryExW},
    },
    core::{PCSTR, w},
};

use crate::{app::filter::Filter, collection::temperature::TempSensorData};

/// `ADL_OK` from the ADL SDK (`adl_defines.h`).
const ADL_OK: c_int = 0;

/// `ADLODNTemperatureType::EDGE`; hotspot/memory vary by driver support,
/// edge is the universally reported one.
const ADL_ODN_TEMP_EDGE: c_int = 1;

/// `ATI_VENDOR_ID` from the ADL SDK.
const ATI_VENDOR_ID: u32 = 0x1002;

/// `ADL_MAX_PATH` from the ADL SDK.
const ADL_MAX_PATH: usize = 256;

/// `ADL_PMLOG_MAX_SENSORS` from the ADL SDK.
const ADL_PMLOG_MAX_SENSORS: usize = 256;

/// GPU die temperature sensors from `ADL_PMLOG_SENSORS`, in preference order.
const ADL_PMLOG_TEMP_SENSORS: &[usize] = &[
    8,  // ADL_PMLOG_TEMPERATURE_EDGE
    27, // ADL_PMLOG_TEMPERATURE_HOTSPOT
    28, // ADL_PMLOG_TEMPERATURE_GFX
];

/// Windows `AdapterInfo` layout from the ADL SDK, including unread fields.
#[repr(C)]
#[derive(Clone)]
struct AdapterInfo {
    size: c_int,
    adapter_index: c_int,
    udid: [u8; ADL_MAX_PATH],
    bus_number: c_int,
    device_number: c_int,
    function_number: c_int,
    vendor_id: c_int,
    adapter_name: [u8; ADL_MAX_PATH],
    display_name: [u8; ADL_MAX_PATH],
    present: c_int,
    exist: c_int,
    driver_path: [u8; ADL_MAX_PATH],
    driver_path_ext: [u8; ADL_MAX_PATH],
    pnp_string: [u8; ADL_MAX_PATH],
    os_display_index: c_int,
}

impl Default for AdapterInfo {
    fn default() -> Self {
        // SAFETY: all-zero is a valid initial state; `size` is set by the
        // caller before handing the buffer to ADL.
        unsafe { std::mem::zeroed() }
    }
}

/// One PMLog sensor reading (`ADLSingleSensorData` in the ADL SDK).
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct PmLogSensor {
    supported: c_int,
    value: c_int,
}

/// `ADLPMLogDataOutput` in the ADL SDK.
#[repr(C)]
struct PmLogData {
    size: c_int,
    sensors: [PmLogSensor; ADL_PMLOG_MAX_SENSORS],
}

impl Default for PmLogData {
    fn default() -> Self {
        Self {
            size: std::mem::size_of::<Self>() as c_int,
            sensors: [PmLogSensor::default(); ADL_PMLOG_MAX_SENSORS],
        }
    }
}

/// Opaque ADL client context (`ADL_CONTEXT_HANDLE`).
type AdlContext = *mut c_void;

/// `ADL_MAIN_MALLOC_CALLBACK` uses the Windows system calling convention.
type AdlMalloc = extern "system" fn(c_int) -> *mut c_void;

type FnCreate = unsafe extern "C" fn(AdlMalloc, c_int, *mut AdlContext) -> c_int;
type FnNumAdapters = unsafe extern "C" fn(AdlContext, *mut c_int) -> c_int;
type FnAdapterInfo = unsafe extern "C" fn(AdlContext, *mut AdapterInfo, c_int) -> c_int;
type FnTempN = unsafe extern "C" fn(AdlContext, c_int, c_int, *mut c_int) -> c_int;
type FnTemp6 = unsafe extern "C" fn(AdlContext, c_int, *mut c_int) -> c_int;
type FnPmLog = unsafe extern "C" fn(AdlContext, c_int, *mut PmLogData) -> c_int;

struct AdlApi {
    // Keep the DLL loaded while the context and function pointers are in use.
    _lib: HMODULE,
    context: AdlContext,
    num_adapters: FnNumAdapters,
    adapter_info: FnAdapterInfo,
    temp_n: Option<FnTempN>,
    temp_6: Option<FnTemp6>,
    pm_log: Option<FnPmLog>,
}

// SAFETY: the ADL2 handle is an opaque client context. All calls using it
// are serialized by the mutex, and the library stays loaded.
unsafe impl Send for AdlApi {}

static ADL: OnceLock<Option<Mutex<AdlApi>>> = OnceLock::new();

unsafe extern "C" {
    fn malloc(size: usize) -> *mut c_void;
}

/// ADL's allocation callback uses the CRT heap, as in the SDK samples.
extern "system" fn adl_malloc(size: c_int) -> *mut c_void {
    if size <= 0 {
        std::ptr::null_mut()
    } else {
        // SAFETY: `size` was checked positive; OOM yields null, which ADL
        // treats as allocation failure.
        unsafe { malloc(size as usize) }
    }
}

/// Raw resolved export, transmuted to its ADL SDK signature at each call
/// site where the concrete type is known.
fn load_raw(lib: HMODULE, name: &[u8]) -> Option<unsafe extern "system" fn() -> isize> {
    // `GetProcAddress` itself just resolves an address; calling the result
    // is where the safety obligations live (handled at each call site).
    unsafe { GetProcAddress(lib, PCSTR(name.as_ptr())) }
}

fn load_adl_library() -> Option<HMODULE> {
    let name = if cfg!(target_pointer_width = "64") {
        w!("atiadlxx.dll")
    } else {
        w!("atiadlxy.dll")
    };

    // SAFETY: the name is NUL-terminated and only System32 is searched.
    unsafe { LoadLibraryExW(name, None, LOAD_LIBRARY_SEARCH_SYSTEM32).ok() }
}

fn init_adl() -> Option<AdlApi> {
    let lib = load_adl_library()?;

    // SAFETY: each address is transmuted only to the signature the ADL SDK
    // declares for that export name. Missing *required* symbols mean this
    // driver has no usable ADL2 surface; missing temperature symbols just
    // rule out that read path.
    unsafe {
        let create: FnCreate = std::mem::transmute(load_raw(lib, b"ADL2_Main_Control_Create\0")?);
        let num_adapters: FnNumAdapters =
            std::mem::transmute(load_raw(lib, b"ADL2_Adapter_NumberOfAdapters_Get\0")?);
        let adapter_info: FnAdapterInfo =
            std::mem::transmute(load_raw(lib, b"ADL2_Adapter_AdapterInfo_Get\0")?);
        let temp_n: Option<FnTempN> =
            load_raw(lib, b"ADL2_OverdriveN_Temperature_Get\0").map(|f| std::mem::transmute(f));
        let temp_6: Option<FnTemp6> =
            load_raw(lib, b"ADL2_Overdrive6_Temperature_Get\0").map(|f| std::mem::transmute(f));
        let pm_log: Option<FnPmLog> =
            load_raw(lib, b"ADL2_New_QueryPMLogData_Get\0").map(|f| std::mem::transmute(f));

        if temp_n.is_none() && temp_6.is_none() && pm_log.is_none() {
            return None;
        }

        let mut context: AdlContext = std::ptr::null_mut();
        if create(adl_malloc, 1, &mut context) != ADL_OK || context.is_null() {
            return None;
        }

        Some(AdlApi {
            _lib: lib,
            context,
            num_adapters,
            adapter_info,
            temp_n,
            temp_6,
            pm_log,
        })
    }
}

/// Decode a NUL-terminated ANSI byte string from ADL.
fn decode_ansi(field: &[u8]) -> String {
    let len = field.iter().position(|&b| b == 0).unwrap_or(field.len());
    String::from_utf8_lossy(&field[..len]).trim().to_string()
}

/// On Windows, ADL's numeric vendor field can differ from the PCI vendor ID.
fn udid_vendor(udid: &str) -> Option<u32> {
    let hex = udid.split("PCI_VEN_").nth(1)?.get(..4)?;
    u32::from_str_radix(hex, 16).ok()
}

/// Read one adapter's temperature in Celsius, if the driver reports it.
fn read_adapter_temp(api: &AdlApi, adapter_index: c_int) -> Option<f32> {
    // SAFETY: `api.context` was created by `ADL2_Main_Control_Create`;
    // out-pointers are stack locals (or caller-owned buffers) valid for
    // the call.
    unsafe {
        let mut milli_celsius: c_int = 0;
        if let Some(temp_n) = api.temp_n
            && temp_n(
                api.context,
                adapter_index,
                ADL_ODN_TEMP_EDGE,
                &mut milli_celsius,
            ) == ADL_OK
        {
            return Some(milli_celsius as f32 / 1000.0);
        }
        if let Some(temp_6) = api.temp_6
            && temp_6(api.context, adapter_index, &mut milli_celsius) == ADL_OK
        {
            return Some(milli_celsius as f32 / 1000.0);
        }
        let mut data = PmLogData::default();
        if (api.pm_log?)(api.context, adapter_index, &mut data) != ADL_OK {
            return None;
        }
        ADL_PMLOG_TEMP_SENSORS
            .iter()
            .map(|&index| &data.sensors[index])
            .find(|reading| reading.supported != 0)
            .map(|reading| reading.value as f32)
    }
}

/// AMD GPU temperatures on Windows via ADL2.
///
/// Returns `None` when no AMD driver/sensor is available. Adapters that
/// fail the temperature read are reported with `temperature: None`, matching
/// the NVIDIA collector's convention, so the widget still lists the GPU.
pub fn get_amd_windows_temps(
    filter: &Option<Filter>, graph_filter: &Option<Filter>,
) -> Option<Vec<TempSensorData>> {
    let api = ADL
        .get_or_init(|| init_adl().map(Mutex::new))
        .as_ref()?
        .lock()
        .ok()?;

    // SAFETY: `api.context` is live; the info buffer is caller-owned and
    // sized for exactly `count` entries.
    unsafe {
        let mut count: c_int = 0;
        if (api.num_adapters)(api.context, &mut count) != ADL_OK || count <= 0 {
            return None;
        }

        let n = count as usize;
        let mut infos: Vec<AdapterInfo> = vec![AdapterInfo::default(); n];
        for info in &mut infos {
            info.size = std::mem::size_of::<AdapterInfo>() as c_int;
        }
        let byte_len = (n * std::mem::size_of::<AdapterInfo>()) as c_int;
        if (api.adapter_info)(api.context, infos.as_mut_ptr(), byte_len) != ADL_OK {
            return None;
        }

        let mut temps = Vec::new();
        // ADL enumerates one entry per display output, so the same physical
        // GPU appears multiple times; dedupe by PCI location.
        let mut seen_pci = Vec::with_capacity(infos.len());
        for info in &infos {
            if info.present == 0 {
                continue;
            }
            let udid = decode_ansi(&info.udid);
            if udid_vendor(&udid) != Some(ATI_VENDOR_ID) {
                continue;
            }
            let pci = (info.bus_number, info.device_number, info.function_number);
            if seen_pci.contains(&pci) {
                continue;
            }
            seen_pci.push(pci);

            let name = decode_ansi(&info.adapter_name);
            if name.is_empty()
                || !(Filter::optional_should_keep(filter, &name)
                    || Filter::optional_should_keep(graph_filter, &name))
            {
                continue;
            }

            temps.push(TempSensorData {
                name,
                temperature: read_adapter_temp(&api, info.adapter_index),
            });
        }

        (!temps.is_empty()).then_some(temps)
    }
}
