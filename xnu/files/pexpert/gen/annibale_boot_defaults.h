#ifndef _ANNIBALE_BOOT_DEFAULTS_H
#define _ANNIBALE_BOOT_DEFAULTS_H

/*
 * The boot-args every K90 payload carried for the finished features. PE_parse_boot_argn() and
 * PE_parse_boot_arg_str() (pexpert/gen/bootargs.c) take an argument from here when the command
 * line does not name it, so a value on the command line always wins. boot_defaults=0 on the
 * command line turns this list off, for runs that must start without these peripherals (the
 * reboot-lk probe, tools/k90auto/make-payload.py --minimal).
 *
 * Only arguments that nothing but the kernel reads belong here. The loader picks what to set up
 * from the payload's own command line (battery=, pcie=, ufs=, ufs_native=, cam=, torch=, cpus=,
 * bootcpu=), init, launchd and the injected libraries read kern.bootargs (root_apfs=,
 * launchd_unsecure_cache=, autounlock=, dl_max=, wifi_awdl=), and the loader puts its own debug=
 * before the payload's; those stay on the command line. So does the modem set (modem=3 bb=1
 * ipa_data=1 ...): a run that names its own modem= mode gets none of it, and an argument left out
 * cannot be written as a value.
 *
 * tools/k90auto/boot_profile.py and xnuloader/mkstandalone.py read this file: keep the value one
 * string of name=value words, one literal per line.
 */
#define ANNIBALE_BOOT_DEFAULTS \
	"small_cores_after=0 " \
	"adreno8=23 adreno8_pause=0 adreno8_fine=0 adreno8_watch=0 adreno8_keep=1 adreno8_return=0 " \
	"adreno8_speed=14 adreno8_secure_preflight=4 gpu_log=0 " \
	"touchscreen=2 touch_poll_us=4000 touch_lat=0 buttons=1 " \
	"sensors_accel_diag=1 sensors_gyro_diag=1 sensors_mag_diag=1 " \
	"metal=1 cpufreq=1 gpu_coherent=1 " \
	"fbwidth=1206 fbheight=2622 fbpitch=460 fb_threads=2 fb_flip=2 fb_beat=0 fb_hz=120 fb_ca_hz=120 " \
	"fb_idle_probe=3 " \
	"pcie_power=1 pcie_sleep_clock=board pcie_bdf=bd_p11.elf pcie_smps_hpm=1 pcie_bt_en=1 " \
	"pcie_aop_pdc=1 pcie_rddm=1 wifi_mlo=1 wifi_station=1 wifi_ba=1 " \
	"ufs_native_auto_hibern8=2 " \
	"bt=4"

#endif /* _ANNIBALE_BOOT_DEFAULTS_H */
