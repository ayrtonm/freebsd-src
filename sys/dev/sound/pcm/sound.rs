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

/* Bindings for PCM sound. */

#![no_std]

use core::ffi::{CStr, c_int, c_void};
use core::marker::PhantomData;
use core::ops::Range;
use core::ptr::NonNull;
use kpi::bindings::{
    device_t, kobj, kobj_t, oss_mixer_enuminfo, pcm_channel, pcmchan_caps, snd_dbuf, snd_mixer,
    snddev_info,
};
use kpi::bus::dma::{BusDmaFlags, BusDmaMem, BusDmaTag};
use kpi::device::{Device, DeviceIf};
use kpi::ffi::{Ptr, Refcounted, Softc, SubClass};
use kpi::kobj::{AsRustType, KobjClass, KobjLayout};
use kpi::prelude::*;
use kpi::vec::Vec;
use kpi::{ErrCode, base, define_interface, define_wrapper_type, gen_bitflag_ops, gen_newtype};

pub type Hz = u32;
pub type PcmSoftc<T> = SubClass<snddev_info, T>;

#[derive(Debug, Default, PartialEq, Eq, Copy, Clone)]
pub struct PcmTrig(i32);

impl AsRustType<'_, PcmTrig> for c_int {
    unsafe fn as_rust_type(&self) -> PcmTrig {
        PcmTrig(*self)
    }
}

#[derive(Debug, Default, PartialEq, Eq, Copy, Clone)]
pub struct PcmDir(i32);

unsafe impl Sync for PcmDir {}
unsafe impl Send for PcmDir {}

impl AsRustType<'_, PcmDir> for c_int {
    unsafe fn as_rust_type(&self) -> PcmDir {
        PcmDir(*self)
    }
}

#[derive(Debug, Default)]
pub struct PcmChannelCaps {
    inner: pcmchan_caps,
    fmtlist: Vec<SndFormat>,
}

impl PcmChannelCaps {
    pub fn new(minspeed: u32, maxspeed: u32, fmtlist: Vec<SndFormat>) -> Result<Self> {
        if fmtlist[fmtlist.len() - 1] != 0 {
            return Err(EINVAL);
        }
        Ok(Self {
            inner: pcmchan_caps {
                minspeed,
                maxspeed,
                fmtlist: fmtlist.as_ptr().cast::<u32>().cast_mut(),
                caps: 0,
            },
            fmtlist,
        })
    }

    pub fn as_ptr(&self) -> *mut pcmchan_caps {
        (&raw const self.inner).cast_mut()
    }

    pub fn get_minspeed(&self) -> u32 {
        self.inner.minspeed
    }

    pub fn get_maxspeed(&self) -> u32 {
        self.inner.maxspeed
    }

    pub fn get_fmtlist(&self) -> &[SndFormat] {
        self.fmtlist.as_slice()
    }
}

unsafe impl Send for PcmChannelCaps {}
unsafe impl Sync for PcmChannelCaps {}

pub struct PcmChannel<D: DeviceIf>(*mut pcm_channel, PhantomData<*const D>);

impl<D: DeviceIf> PcmChannel<D> {
    pub fn as_ptr(&self) -> *mut pcm_channel {
        self.0
    }
}

// SAFETY: The pcm_channel is owned by the sound KPI and only accessed through its functions
unsafe impl<D: DeviceIf> Sync for PcmChannel<D> {}
unsafe impl<D: DeviceIf> Send for PcmChannel<D> {}

impl<D: DeviceIf> AsRustType<'_, PcmChannel<D>> for *mut pcm_channel {
    unsafe fn as_rust_type(&self) -> PcmChannel<D> {
        assert!(!self.is_null());
        PcmChannel(*self, PhantomData)
    }
}

pub type SndFormat = u32;

define_wrapper_type!(SndDbuf, snd_dbuf);

unsafe impl Sync for SndDbuf {}
unsafe impl Send for SndDbuf {}

unsafe impl Refcounted for SndDbuf {
    fn acquire_ref(t: &Self) {
        unsafe { bindings::sndbuf_ref(t.as_ptr()) };
    }

    unsafe fn release_ref(ptr: NonNull<SndDbuf>) -> bool {
        unsafe { bindings::sndbuf_rele(ptr.as_ptr().cast::<snd_dbuf>()) };
        false
    }
}

impl SndDbuf {
    pub fn block_size(&self) -> u32 {
        unsafe { (*self.as_ptr()).blksz }
    }

    pub fn buffer_size(&self) -> u32 {
        unsafe { (*self.as_ptr()).bufsize }
    }

    pub fn block(buf: Ptr<SndDbuf>, offset: u32) -> Result<BusDmaMem<SndDbuf>> {
        let block_size = buf.block_size();
        let end = offset.checked_add(block_size).ok_or(EINVAL)?;
        if block_size == 0 || offset % block_size != 0 || end > buf.buffer_size() {
            return Err(EINVAL);
        }
        let base = NonNull::new(unsafe { (*buf.as_ptr()).buf }).ok_or(ENXIO)?;
        let ptr = unsafe { base.byte_add(offset as usize) };
        Ok(unsafe { BusDmaMem::new(buf, ptr, block_size as usize) })
    }
}

#[allow(unused_variables)]
pub trait ChannelIf: KobjClass + KobjLayout<Layout = kobj> {
    type Channel: 'static + Sync + Refcounted;

    type Driver: DeviceIf;

    fn channel_init(
        sc: &Softc<<Self::Driver as DeviceIf>::Softc>,
        devinfo: &Self::Channel,
        buf: &SndDbuf,
        c: PcmChannel<Self::Driver>,
        dir: PcmDir,
    ) {
        unimplemented!()
    }
    fn channel_free(_: kobj_t, ch: Ptr<Self::Channel>) -> Result<()> {
        unimplemented!()
    }
    fn channel_setformat(_: kobj_t, ch: &Self::Channel, format: u32) -> Result<()> {
        unimplemented!()
    }
    fn channel_setspeed(_: kobj_t, ch: &Self::Channel, speed: Hz) -> Hz {
        unimplemented!()
    }
    fn channel_setblocksize(_: kobj_t, ch: &Self::Channel, blocksize: u32) -> u32 {
        unimplemented!()
    }
    fn channel_trigger(_: kobj_t, ch: &Self::Channel, go: PcmTrig) -> Result<()> {
        unimplemented!()
    }
    fn channel_getptr(_: kobj_t, ch: &Self::Channel) -> u32 {
        unimplemented!()
    }
    fn channel_getcaps(_: kobj_t, ch: &Self::Channel) -> *mut pcmchan_caps {
        unimplemented!()
    }
}

// Copy whatever the fuck MIXER_DECLARE is doing...
pub const MIXER_KOBJ_SIZE: usize = 512 + size_of::<kobj>() + size_of::<oss_mixer_enuminfo>();

// a SOUND_MIXER_* bit
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(transparent)]
pub struct MixerDev(u32);

// SOUND_MASK_* bitmask
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
#[repr(C)]
pub struct MixerMask(u32);
gen_bitflag_ops!(MixerMask);

impl From<MixerDev> for MixerMask {
    fn from(d: MixerDev) -> Self {
        MixerMask(1 << d.0)
    }
}

define_wrapper_type!(SndMixer, snd_mixer);

define_wrapper_type!(SndMixerMut, snd_mixer);

impl SndMixerMut {
    pub fn as_snd_mixer(&self) -> &SndMixer {
        let ptr = self.as_ptr();
        unsafe { ptr.cast::<SndMixer>().as_ref().unwrap() }
    }
}

pub trait MixerIf: KobjClass + KobjLayout<Layout = [u8; MIXER_KOBJ_SIZE]> {
    type DevInfo: Sync;

    fn mix_getdevinfo(m: &SndMixer) -> &Self::DevInfo {
        // TODO: Check kobj class
        unsafe { bindings::mix_getdevinfo(m.as_ptr()).cast::<Self::DevInfo>().as_ref().unwrap() }
    }

    fn mixer_init(m: &SndMixerMut) -> Result<()> {
        unimplemented!()
    }
    fn mixer_reinit(m: &SndMixer) -> Result<()> {
        unimplemented!()
    }
    fn mixer_set(
        m: &SndMixer,
        dev: u32,
        left: u32,
        right: u32,
    ) -> Result<()> {
        unimplemented!()
    }
    fn mixer_setrecsrc(m: &SndMixer, src: u32) -> u32 {
        unimplemented!()
    }
    fn mixer_uninit(m: &SndMixer) -> Result<()> {
        unimplemented!()
    }
}

define_interface! {
    in ChannelIf
    unsafe fn channel_init(obj: kobj_t, devinfo: *mut void, b: *mut snd_dbuf, c: *mut pcm_channel, dir: int) -> *mut void,
        with desc channel_init_desc
        and typedef channel_init_t,
        with init glue {
            let obj: kobj_t = obj;
            let c: PcmChannel<_> = c;
            let chan_ptr: *mut pcm_channel = c.as_ptr();
            let dev_ptr = unsafe { (*chan_ptr).dev };
            let void_ptr = unsafe { bindings::device_get_softc(dev_ptr) };
            type Driver = <SelfType as ChannelIf>::Driver;
            type DriverSoftc = kpi::ffi::Softc<<Driver as DeviceIf>::Softc>;
            let sc_ptr = void_ptr.cast::<DriverSoftc>();
            let obj = unsafe { sc_ptr.as_ref().unwrap() };
        },
        with drop glue |_res| {
            return core::ptr::from_ref(devinfo).cast_mut().cast::<c_void>();
        },
        is infallible;
    unsafe fn channel_setformat(obj: kobj_t, ch: *mut void, format: u32) -> int,
        with desc channel_setformat_desc
        and typedef channel_setformat_t;
    unsafe fn channel_setspeed(obj: kobj_t, ch: *mut void, speed: u32) -> u32,
        with desc channel_setspeed_desc
        and typedef channel_setspeed_t,
        is infallible;
    unsafe fn channel_setblocksize(obj: kobj_t, ch: *mut void, blocksize: u32) -> u32,
        with desc channel_setblocksize_desc
        and typedef channel_setblocksize_t,
        is infallible;
    unsafe fn channel_trigger(obj: kobj_t, ch: *mut void, go: int) -> int,
        with desc channel_trigger_desc
        and typedef channel_trigger_t;
    unsafe fn channel_getptr(obj: kobj_t, ch: *mut void) -> u32,
        with desc channel_getptr_desc
        and typedef channel_getptr_t,
        is infallible;
    unsafe fn channel_getcaps(obj: kobj_t, ch: *mut void) -> *mut pcmchan_caps,
        with desc channel_getcaps_desc
        and typedef channel_getcaps_t,
        is infallible;
    unsafe fn channel_free(obj: kobj_t, ch: *mut void) -> int,
        with desc channel_free_desc
        and typedef channel_free_t;
}

define_interface! {
    in MixerIf
    unsafe fn mixer_reinit(m: *mut snd_mixer) -> c_int,
        with desc mixer_reinit_desc
        and typedef mixer_reinit_t;
    unsafe fn mixer_init(m: *mut snd_mixer) -> c_int,
        with desc mixer_init_desc
        and typedef mixer_init_t;
    unsafe fn mixer_uninit(m: *mut snd_mixer) -> c_int,
        with desc mixer_uninit_desc
        and typedef mixer_uninit_t;
    unsafe fn mixer_set(m: *mut snd_mixer, dev: u_int, left: u_int, right: u_int) -> c_int,
        with desc mixer_set_desc
        and typedef mixer_set_t;
    unsafe fn mixer_setrecsrc(m: *mut snd_mixer, src: u32) -> u32,
        with desc mixer_setrecsrc_desc
        and typedef mixer_setrecsrc_t,
        is infallible;
}

pub mod prelude {
    use super::*;

    gen_newtype! {
        PcmDir as i32,
        PCMDIR_PLAY,
        PCMDIR_REC,
    }

    gen_newtype! {
        PcmTrig as i32,
        PCMTRIG_START,
        PCMTRIG_STOP,
        PCMTRIG_ABORT,
        PCMTRIG_EMLDMAWR,
        PCMTRIG_EMLDMARD,
    }

    gen_newtype! {
        MixerDev as u32,
        SOUND_MIXER_VOLUME,
        SOUND_MIXER_BASS,
        SOUND_MIXER_TREBLE,
        SOUND_MIXER_SYNTH,
        SOUND_MIXER_PCM,
        SOUND_MIXER_SPEAKER,
        SOUND_MIXER_LINE,
        SOUND_MIXER_MIC,
        SOUND_MIXER_CD,
        SOUND_MIXER_IMIX,
        SOUND_MIXER_ALTPCM,
        SOUND_MIXER_RECLEV,
        SOUND_MIXER_IGAIN,
        SOUND_MIXER_OGAIN,
        SOUND_MIXER_LINE1,
        SOUND_MIXER_LINE2,
        SOUND_MIXER_LINE3,
        SOUND_MIXER_DIGITAL1,
        SOUND_MIXER_DIGITAL2,
        SOUND_MIXER_DIGITAL3,
        SOUND_MIXER_PHONEIN,
        SOUND_MIXER_PHONEOUT,
        SOUND_MIXER_VIDEO,
        SOUND_MIXER_RADIO,
        SOUND_MIXER_MONITOR,
    }

    gen_newtype! {
        MixerMask as u32,
        SOUND_MASK_VOLUME,
        SOUND_MASK_BASS,
        SOUND_MASK_TREBLE,
        SOUND_MASK_SYNTH,
        SOUND_MASK_PCM,
        SOUND_MASK_SPEAKER,
        SOUND_MASK_LINE,
        SOUND_MASK_MIC,
        SOUND_MASK_CD,
        SOUND_MASK_IMIX,
        SOUND_MASK_ALTPCM,
        SOUND_MASK_RECLEV,
        SOUND_MASK_IGAIN,
        SOUND_MASK_OGAIN,
        SOUND_MASK_LINE1,
        SOUND_MASK_LINE2,
        SOUND_MASK_LINE3,
        SOUND_MASK_DIGITAL1,
        SOUND_MASK_DIGITAL2,
        SOUND_MASK_DIGITAL3,
        SOUND_MASK_PHONEIN,
        SOUND_MASK_PHONEOUT,
        SOUND_MASK_VIDEO,
        SOUND_MASK_RADIO,
        SOUND_MASK_MONITOR,
    }

    pub fn pcm_getflags(dev: &Device) -> u32 {
        unsafe { bindings::pcm_getflags(dev.as_ptr()) }
    }

    pub fn pcm_setflags(dev: &Device, flags: u32) {
        unsafe { bindings::pcm_setflags(dev.as_ptr(), flags) }
    }

    pub fn pcm_init<T>(sc: &Softc<PcmSoftc<T>>) -> Result<()> {
        let pcm_sc: &PcmSoftc<T> = sc;
        let base_sc = base!(&pcm_sc);
        unsafe { bindings::pcm_init(sc.device().as_ptr(), base_sc.cast::<c_void>()) };
        Ok(())
    }

    pub fn pcm_addchan<C: ChannelIf>(
        sc: &Softc<<C::Driver as DeviceIf>::Softc>,
        dir: PcmDir,
        chan_class: &'static C,
        devinfo: Ptr<C::Channel>,
    ) -> Result<()> {
        let dir = dir.0;
        let class = C::get_class();
        let arg = Ptr::into_raw(devinfo);
        let res = unsafe {
            bindings::pcm_addchan(sc.device().as_ptr(), dir, class, arg.cast::<c_void>())
        };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    pub fn pcm_register(dev: &Device, name: &'static CStr) -> Result<()> {
        let res = unsafe { bindings::pcm_register(dev.as_ptr(), name.as_ptr().cast_mut()) };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    pub fn pcm_getbuffersize(dev: &Device, size: Range<u32>, default: u32) -> usize {
        let dev_ptr = dev.as_ptr();
        let min_sz = size.start;
        let max_sz = size.end;
        let res = unsafe { bindings::pcm_getbuffersize(dev_ptr, min_sz, default, max_sz) };
        res as usize
    }

    pub fn snd_format(f: i32, c: u32, e: u32) -> SndFormat {
        unsafe { bindings::fn_SND_FORMAT(f as u32, c, e) }
    }

    pub fn sndbuf_alloc(
        buf: &SndDbuf,
        tag: &BusDmaTag,
        flags: Option<BusDmaFlags>,
        size: u32,
    ) -> Result<()> {
        let flags = match flags {
            Some(f) => f.0,
            None => 0,
        };
        let res = unsafe { bindings::sndbuf_alloc(buf.as_ptr(), tag.as_ptr(), flags, size) };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    pub fn sndbuf_resize(buf: &SndDbuf, block_count: u32, block_size: u32) -> Result<()> {
        let res = unsafe { bindings::sndbuf_resize(buf.as_ptr(), block_count, block_size) };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    pub fn sndbuf_ref(buf: &SndDbuf) -> Ptr<SndDbuf> {
        Ptr::from_ref(buf)
    }

    pub fn sndbuf_rele(buf: Ptr<SndDbuf>) {
        drop(buf);
    }

    pub fn chn_intr<D: DeviceIf>(chan: &PcmChannel<D>) {
        unsafe { bindings::chn_intr(chan.as_ptr()) }
    }

    pub fn mixer_init<M: MixerIf<DevInfo = Softc<T>>, T>(
        sc: &Softc<T>,
        mixer_class: &'static M,
    ) -> Result<()> {
        let arg = core::ptr::from_ref(sc).cast_mut().cast::<c_void>();
        let class = M::get_class();
        let res = unsafe { bindings::mixer_init(sc.device().as_ptr(), class, arg) };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    // This calls channel_free for each channel and mixer_uninit, the former triggers calls to the
    // rust channel_free impl which drops each channel's Arc and the latter triggers calls to the rust mixer_uninit
    // release the refcount in Mixer
    pub fn pcm_unregister(dev: &Device) -> Result<()> {
        let res = unsafe { bindings::pcm_unregister(dev.as_ptr()) };
        if res != 0 {
            return Err(ErrCode::from(res));
        }
        Ok(())
    }

    pub fn mix_setdevs(m: &SndMixerMut, f: MixerMask) {
        unsafe { bindings::mix_setdevs(m.as_ptr(), f.0) }
    }
    pub fn mix_setrecdevs(m: &SndMixerMut, f: MixerMask) {
        unsafe { bindings::mix_setrecdevs(m.as_ptr(), f.0) }
    }
    pub fn mix_setparentchild(m: &SndMixerMut, parent: MixerDev, childs: MixerMask) {
        unsafe { bindings::mix_setparentchild(m.as_ptr(), parent.0, childs.0) }
    }
    pub fn mix_setrealdev(m: &SndMixerMut, dev: MixerDev, realdev: Option<MixerDev>) {
        use kpi::bindings::SOUND_MIXER_NONE;

        let real = realdev.map_or(SOUND_MIXER_NONE as u32, |d| d.0);
        unsafe { bindings::mix_setrealdev(m.as_ptr(), dev.0, real) }
    }
    pub fn mix_setmutedevs(m: &SndMixerMut, v: MixerMask) {
        unsafe { bindings::mix_setmutedevs(m.as_ptr(), v.0) }
    }
}
