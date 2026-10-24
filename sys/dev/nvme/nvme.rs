/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025 Ayrton Muñoz
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#![no_std]

use core::pin::Pin;
use core::ffi::{c_void, c_int};
use kpi::bindings::{device_t, nvme_controller, nvme_command,bus_dmamap,bus_dma_tag, nvme_qpair, nvme_tracker};
use kpi::device::{DeviceIf, Device};
use kpi::ffi::{SubClass, SubClassOf, Softc};
use kpi::driver::Driver;
use kpi::prelude::*;
use kpi::{ErrCode, base, define_interface};
use core::ptr::NonNull;
use kpi::kobj::AsRustType;
use kpi::{define_wrapper_type, define_getter};
use core::marker::PhantomData;

pub type NvmeSoftc<T> = SubClass<nvme_controller, T>;

define_wrapper_type!(NvmeQpair, nvme_qpair);
define_wrapper_type!(NvmeTracker, nvme_tracker);

impl NvmeTracker {
    define_getter!(cid, u16);
}

impl NvmeQpair {
    define_getter!(queuemem_map, *mut bus_dmamap);
    define_getter!(dma_tag, *mut bus_dma_tag);
    define_getter!(sq_tdbl_off, u32);
    define_getter!(cmd, *mut nvme_command);
    define_getter!(id, u32);
    define_getter!(cid_base, u16);
}

pub mod prelude {
    use super::*;

    pub fn nvme_setup_intr<T>(dev: &Device, sc: &NvmeSoftc<T>) -> Result<()> {
        let res = unsafe {
            bindings::bus_setup_intr(
                dev.as_ptr(),
                base!(sc->res),
                INTR_TYPE_MISC.0 | INTR_MPSAFE.0,
                None,
                Some(bindings::nvme_ctrlr_shared_handler),
                base!(&sc).cast::<c_void>(),
                base!(&sc->tag),
            )
        };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    pub fn nvme_qpair_construct_default<T>(
        dev: &Device,
        qpair: &NvmeQpair,
        num_entries: u32,
        num_trackers: u32,
        sc: &NvmeSoftc<T>,
    ) -> Result<()> {
        let res = unsafe {
            bindings::nvme_qpair_construct(dev.as_ptr(), qpair.as_ptr(), num_entries, num_trackers, base!(&sc))
        };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }
}

#[allow(unused_variables)]
pub trait NvmeIf: DeviceIf
where
    <Self as DeviceIf>::Softc: SubClassOf<nvme_controller>,
{
    fn nvme_delayed_attach(sc: &Softc<Self::Softc>, ctrlr: *mut nvme_controller) -> Result<()> {
        unimplemented!()
    }
    fn nvme_enable(sc: &Softc<Self::Softc>) {
        unimplemented!()
    }
    fn nvme_sq_enter(sc: &Softc<Self::Softc>, qpair: &NvmeQpair, tr: &NvmeTracker) -> u32 {
        unimplemented!()
    }
    fn nvme_sq_leave(sc: &Softc<Self::Softc>, qpair: &NvmeQpair, tr: &NvmeTracker) {
        unimplemented!()
    }
    fn nvme_cq_done(sc: &Softc<Self::Softc>, qpair: &NvmeQpair, tr: &NvmeTracker) {
        unimplemented!()
    }
    fn nvme_qpair_construct(
        sc: &Softc<Self::Softc>,
        qpair: &NvmeQpair,
        num_entries: u32,
        num_trackers: u32,
        ctrlr: *mut nvme_controller,
    ) -> Result<()> {
        unimplemented!()
    }
    fn nvme_attach(dev: &Device) -> Result<()> {
        assert_eq!(device_get_driver(dev), <Self as Driver>::DRIVER);
        let res = unsafe { bindings::nvme_attach(dev.as_ptr()) };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

}

define_interface! {
    in NvmeIf
    unsafe fn nvme_delayed_attach(dev: device_t, ctrlr: *mut nvme_controller) -> int,
        with desc nvme_delayed_attach_desc
        and typedef nvme_delayed_attach_t;
    unsafe fn nvme_enable(dev: device_t),
        with desc nvme_enable_desc
        and typedef nvme_enable_t;
    unsafe fn nvme_sq_enter(dev: device_t, qpair: *mut nvme_qpair, tr: *mut nvme_tracker) -> u32,
        with desc nvme_sq_enter_desc
        and typedef nvme_sq_enter_t,
        is infallible;
    unsafe fn nvme_sq_leave(dev: device_t, qpair: *mut nvme_qpair, tr: *mut nvme_tracker),
        with desc nvme_sq_leave_desc
        and typedef nvme_sq_leave_t;
    unsafe fn nvme_cq_done(dev: device_t, qpair: *mut nvme_qpair, tr: *mut nvme_tracker),
        with desc nvme_cq_done_desc
        and typedef nvme_cq_done_t;
    unsafe fn nvme_qpair_construct(dev: device_t, qpair: *mut nvme_qpair, num_entries: u32, num_trackers: u32, ctrlr: *mut nvme_controller) -> int,
        with desc nvme_qpair_construct_desc
        and typedef nvme_qpair_construct_t;
}
