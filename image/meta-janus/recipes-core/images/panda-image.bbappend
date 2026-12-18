# Add custom packages to the PandA image.
# NB: rt-sched (RT-throttle disable) recipe exists but is intentionally NOT
# installed: with connection threads off CPU1 the bridge shows no throttle
# stall (genprobe: 0ms in both states), so it has no measured benefit and
# keeping RT throttling retains the runaway-RT safety net. Re-add " rt-sched"
# only if a heavier real optimiser measurably reintroduces GEN gaps.
IMAGE_INSTALL:append = " irq-affinity kernel-module-l2-lockdown rt-tests"
