# CMD / Silicon Image 3112 / 3114 / 3512 SATA CAM SIM

Yes, this is a KLD that supports Silicon Image controllers under FreeBSD 4.11

**DISCLAIMER:**

It is _beta quality_, although I extensively use it with SSDs for large
GIT repository storage.

Based on a number of Open Source code (including U-Boot and Linux Kernel).
It requires CAM in kernel and appears as a SCSI device.

Use `camcontrol(1)` to `rescan/devlist` if loaded at runtime.

I also use it loaded at boot time via `/boot/loader.conf`.