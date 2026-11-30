/// Requests 1 ms Windows timer resolution for the lifetime of a control loop.
#[must_use]
pub(crate) struct TimerResolution {
    #[cfg(windows)]
    active: bool,
}

impl TimerResolution {
    pub(crate) fn acquire() -> Self {
        #[cfg(windows)]
        {
            let active = unsafe { windows_sys::Win32::Media::timeBeginPeriod(1) } == 0;
            if active {
                log::info!("Windows timer resolution requested at 1 ms");
            } else {
                log::warn!("Windows timeBeginPeriod(1) failed");
            }
            Self { active }
        }

        #[cfg(not(windows))]
        {
            Self {}
        }
    }
}

impl Drop for TimerResolution {
    fn drop(&mut self) {
        #[cfg(windows)]
        if self.active {
            unsafe {
                windows_sys::Win32::Media::timeEndPeriod(1);
            }
            log::info!("Released 1 ms Windows timer resolution request");
        }
    }
}
