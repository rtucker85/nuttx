=====================================
Full Bridge over Two Half-Bridges
=====================================

``CONFIG_MOTOR_FBRIDGE`` (``drivers/motor/fbridge.c``,
``include/nuttx/motor/fbridge.h``) turns two half-bridges, with the load
across their outputs, into one character device for bidirectional control:
a signed duty, a signed voltage, or a signed current held by a PI loop,
with signed current feedback.  The board supplies the lower half: the two
PWMs, the coast control, and the current and supply samples.  The upper
half has everything that runs per sample.

Drive
=====

Sign-magnitude with slow decay: a duty of +d PWMs side A at d with side B
held low; -d is the reverse; 0 holds both low, so the load is shorted
(brake).  **Brake is the safe state**: the device starts in it, and goes
back to it when the writer closes, when the watchdog runs out and on a
current-limit fault.  Coast (both outputs off) is a mode of its own, and
is what a hardware fault (``fbridge_hwfault()``) leaves.

======================  =================================================
Mode                    Set-point
======================  =================================================
``FBRIDGE_MODE_BRAKE``  none (both low sides on)
``FBRIDGE_MODE_COAST``  none (both outputs off)
``FBRIDGE_MODE_DUTY``   ``FBRIDGEIOC_SETDUTY``: b16, -1 to 1
``FBRIDGE_MODE_VOLTAGE``  ``FBRIDGEIOC_SETVOLTAGE``: mV; duty = V / VBAT
``FBRIDGE_MODE_CURRENT``  ``FBRIDGEIOC_SETCURRENT``: mA; PI loop in volts
======================  =================================================

Each duty passes through, in order: the mode, ``max_duty``, the current
limit, the brake of ``reverse_us`` before a sign change, and the ``slew``
limit (rises in magnitude only).

Current feedback
================

The lower half samples each side's current (a high-side sense such as the
DRV8145's IPROPI only sees current while that side's high side is on) in
the middle of the on-time but not before ``settle_ns`` after the edge, and
VBAT at the same moment, every ``loop_div`` PWM periods, then calls
``fbridge_tick()``.  The tick:

- takes the active side's sample as the on-time current, signed;
- removes each side's offset, tracked from the idle side while autozero is
  on, and applies the calibration gain;
- marks the sample usable if the on-time was at least ``settle_ns`` plus
  1 us (``FBRIDGE_FLAG_VALID``); a shorter one is counted in ``invalid``
  and estimated;
- turns it into the average current by the load model: ``INDUCTIVE`` (a
  motor: the current hardly changes over a period, so the on-time sample
  is the average) or ``RESISTIVE`` (the average is the on-time current
  times the duty);
- runs the limit, the watchdog and the loop, applies the new duty, and
  every ``decimate`` ticks adds a ``struct fbridge_sample_s`` to the ring
  that ``read()`` and ``poll()`` serve.

Current loop
============

``V = kp e + ki integral(e)``, in mV per A and mV per A per s, on the
average current; the integral is clamped to what ``max_duty`` of VBAT can
give, and the result goes through the voltage mode's duty = V / VBAT.  On
a load of resistance R the closed loop settles with a time constant of
about ``(R + kp) / ki``; keep ``kp`` below about R, as each sample is seen
a tick late.  The defaults (2 V/A, 2000 V/A/s) settle in about 4 ms on
6.2 ohms.  Below ``vmin_mv`` of VBAT the voltage and current modes brake
(``FBRIDGE_FLAG_LOWVBAT``).

Safety
======

- **One writer.**  A second ``open()`` for writing fails with ``EBUSY``;
  any number may open read-only, and only the writer may change anything
  (``EPERM``).  The writer's ``close()`` brakes.
- **Watchdog.**  In the duty, voltage and current modes, a set-point or
  ``FBRIDGEIOC_KEEPALIVE`` must come every ``timeout_ms`` or the bridge
  brakes (``FBRIDGE_FLAG_TIMEOUT``).
- **Current limit.**  A usable on-time current over ``ilimit_ma`` halves
  the duty at once (``FBRIDGE_FLAG_LIMITED``); ``ilimit_us`` of it is
  ``FBRIDGE_FAULT_ILIMIT``.
- **Faults latch** (also across close and open) until
  ``FBRIDGEIOC_CLEARFAULT``, and meanwhile only brake and coast are
  accepted (``EIO``).

The lower half is set up at the first ``open()`` and shut down at the last
``close()``.  The configuration and calibration persist between opens.

Lower half
==========

.. code-block:: c

   struct fbridge_ops_s
   {
     int  (*setup)(lower, const struct fbridge_hwcfg_s *cfg);
     int  (*shutdown)(lower);
     void (*drive)(lower, b16_t duty);     /* interrupt-safe */
     void (*coast)(lower, bool coast);     /* interrupt-safe */
     int  (*status)(lower, uint8_t fault[2]);
     int  (*clearfault)(lower);
   };

``setup()`` may be called again while running, with a new frequency,
``loop_div`` or ``settle_ns`` (only in brake or coast).  The lower half
calls ``fbridge_tick()`` once per loop from its sampling interrupt and
``fbridge_hwfault()`` from a fault interrupt.

kart-dev
========

``boards/kart-dev/src/am263x_fbridge.c`` registers ``/dev/fbridge0`` over
the two DRV8145s (``/dev/hb0`` side A, ``/dev/hb1`` side B).  While open it
claims both half-bridges (``DRV8145IOC_CLAIM``: their output changes return
``EBUSY``), runs them in PWM mode with only the ePWM compares changing, and
triggers the MCU ADCs from the ePWMs' SOCA (``AM263X_EPWM_SOC_MID_DUTY``
with the settle floor).  VBAT's ADC moves to whichever ePWM is switching.
The NSH command ``fb`` drives and watches it.
