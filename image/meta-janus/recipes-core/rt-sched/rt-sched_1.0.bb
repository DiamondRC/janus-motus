# Disables RT throttling so the isolated-CPU1 LQR bridge busy-spin is never
# paused by the kernel's RT bandwidth cap. See the .conf for the rationale and
# the on-hardware validation (RCU-stall / hung-task) before relying on it.
#
# NOT in panda-image yet: validate the throttle disable live
# (echo -1 > /proc/sys/kernel/sched_rt_runtime_us) first, then add
# `rt-sched` to IMAGE_INSTALL in recipes-core/images/panda-image.bbappend.
SUMMARY = "Disable RT throttling for the isolated LQR bridge core"
LICENSE = "CLOSED"

SRC_URI = "file://60-rt-sched.conf"
S = "${WORKDIR}"

do_install() {
    install -d ${D}${sysconfdir}/sysctl.d
    install -m 0644 ${WORKDIR}/60-rt-sched.conf ${D}${sysconfdir}/sysctl.d/60-rt-sched.conf
}

FILES:${PN} = "${sysconfdir}/sysctl.d/60-rt-sched.conf"
