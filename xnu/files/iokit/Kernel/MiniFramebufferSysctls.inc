/* kern.annibale display controls and readouts. Included by MiniIOMobileFramebuffer.cpp. */

SYSCTL_DECL(_kern_annibale);

static int
fb_overlay_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int value = owner != NULL && owner->fOverlay.enabled;
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	owner->overlaySetEnabled(value != 0);
	IOLockUnlock(owner->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_overlay, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_overlay_control, "I", "Draw the framebuffer performance overlay");


static int
fb_overlay_orientation_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int value = owner != NULL ? (int)owner->fOverlay.interface_orientation : 0;
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	if (value < 0 || value > FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT) {
		return EINVAL;
	}
	IOLockLock(owner->fLock);
	owner->overlaySetInterfaceOrientation((uint32_t)value);
	IOLockUnlock(owner->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_orientation, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_overlay_orientation_control, "I", "Interface orientation for the framebuffer performance overlay");

static int
fb_display_activity SYSCTL_HANDLER_ARGS
{
	char text[320];
	uint32_t gdsc = 0, ahb = 0, mdp = 0, frames = 0, tear = 0, autorefresh = 0;
	bool readable = false;
	uint32_t intf = __atomic_load_n(&gFBIdleProbeIntf, __ATOMIC_ACQUIRE);

	if (intf != 0) {
		gdsc = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_GDSCR);
		ahb = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_AHB_CBCR);
		mdp = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_MDP_CBCR);
		/* MDSS register reads require a powered domain and running register clocks. */
		if (flip.mdss != 0 && intf >= 1 && intf <= 2 &&
		    (gdsc >> 31) != 0 && ((ahb | mdp) >> 31) == 0) {
			uint32_t base = FLIP_INTF(intf);
			frames = flip_rd(base + FLIP_INTF_FRAME_COUNT);
			tear = flip_rd(base + FLIP_INTF_TEAR_COUNT);
			autorefresh = flip_rd(base + FLIP_INTF_AUTOREFRESH);
			readable = true;
		}
	}
	int n = snprintf(text, sizeof(text), "vsync_ticks=%llu vsync_sent=%llu dcs_mode=%u brightness_requested=%u brightness_sent=%u",
	    (unsigned long long)__atomic_load_n(&gFBVSyncTicks, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&gFBVSyncNotifications, __ATOMIC_RELAXED), gDcs,
	    MiniIOMobileFramebufferDCSWanted(), __atomic_load_n(&dcs.sent, __ATOMIC_RELAXED));
	if (n < 0 || (size_t)n >= sizeof(text)) {
		return EOVERFLOW;
	}
	int m = snprintf(text + n, sizeof(text) - (size_t)n,
	    " mdss_readable=%u intf=%u gdsc=%u ahb=%u mdp=%u frames=%u tear=%u autorefresh=%u",
	    (unsigned)readable, intf, gdsc, ahb, mdp, frames, tear, autorefresh);
	if (m < 0 || (size_t)m >= sizeof(text) - (size_t)n) {
		return EOVERFLOW;
	}
	return SYSCTL_OUT(req, text, (size_t)n + (size_t)m + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, display_activity, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_display_activity, "A", "Framebuffer notifications and DCS brightness values");

static int
fb_autorefresh_probe SYSCTL_HANDLER_ARGS
{
	int value = 0, changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value < 1 || value > 4) {
		return EINVAL;
	}
	IOMobileFramebuffer *owner = gFBInstance;
	if (gFBIdleProbe != 2 || owner == NULL || dcs.lock == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	IOLockLock(dcs.lock);
	if (value == 4) {
		error = flip_resume_probe_locked("manual", true) ? 0 : EIO;
	} else {
		static const unsigned pause_seconds[] = {0, 8, 80};
		unsigned seconds = pause_seconds[value - 1];
		error = seconds != 0 && !owner->fPowerOffRequested ? EBUSY : flip_probe_autorefresh(seconds);
	}
	IOLockUnlock(dcs.lock);
	IOLockUnlock(owner->fLock);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, display_autorefresh_probe, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_autorefresh_probe, "I", "fb_idle_probe=2: 1 samples a short pause; 2 and 3 pause up to 8 and 80 seconds; 4 resumes");
