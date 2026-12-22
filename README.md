# sunnypilot — Cooperative Steering (VTB)

> **Nudge the steering wheel without disengaging.** Cooperative steering for angle-control Teslas, at low speed.

This is a [sunnypilot](https://github.com/sunnypilot/sunnypilot) fork that ports dzid26's **Virtual
Torque Blending (VTB)**. On angle-control Teslas, openpilot tells the EPS *where to put the wheel* —
there's no torque knob to push against, so any driver input normally has to either be ignored or kill
lateral control. VTB reads the driver's torque on the steering column, turns it into a **bounded
steering-angle offset**, and **adds it on top of openpilot's commanded angle**. You can nudge the wheel
to reposition in a lane, ease around an obstacle, or tighten a slow turn — and lateral stays engaged.
The mapping comes from the vehicle model, so the same effort buys a big motion in a parking lot and a
subtle one on the highway, with no gain tables to maintain.

## ✨ What this fork adds

- **Cooperative Steering (VTB)** — driver torque → bounded steering-angle offset blended onto
  openpilot's path; lateral stays active for nudges below the hands-on / hard-yank limits.
- **Speed-aware stiffness, for free** — the torque-to-angle gain falls out of the bicycle model
  (`κ = a_lat / v²`), so authority shrinks ≈ 1/v² as you speed up. No separate low/high-speed modes.
- **MADS screen button** — toggle steering engagement by tapping the infotainment screen with a
  configurable number of fingers (Off / 3 / 4 / 5), with a fix for the finger-count desync that caused
  "TAKE CONTROL IMMEDIATELY" storms. The count is a floor, so a lower setting also engages on
  higher-finger gestures.
- **Steering-wheel tilt buttons** — tilting the right scroll wheel left or right works as a button: each direction
  can cycle the driving personality (like a distance button) or toggle MADS (like the screen gesture). This also fixes
  a driving personality that changed by itself: older builds read a roll of the scroll wheel with the accelerator
  pressed as a personality button.
- **Cooperative longitudinal** — a tap on the accelerator doesn't kill ACC; longitudinal blends the
  same way steering does (brake still disengages).
- **Shadow-mode inertia compensation** — a steering-inertia feed-forward term is computed and logged
  every frame for offline tuning, but never steers (yet). Offline tooling under `openpilot/tools/sunnypilot/vtb/`.
- **Big model via jetlink (experimental, comma 4, iOS device link by default)** — runs openpilot's big driving model on a
  supported iOS device or a Mac plugged into the comma 4's USB-C port, with the small model as the fallback; losing
  the link while steering disengages. See [below](#-big-model-via-jetlink-experimental-ios-device-link-by-default).

## ✅ Requirements

- A **comma 4** (the primary development device) or a comma 3X, running **AGNOS 20.8-sunnypilot.1** (sunnypilot's own AGNOS build — the version this build pins in `launch_env.sh`; a device on any other version, older or comma's stock 20.8, prompts to update before it will start).
- An **angle-control Tesla** (Model 3 / Model Y). The feature is Tesla-only and no-ops on other brands.

## 🚀 Enabling it

1. Turn on **Cooperative Steering** (editable **offroad only**):
   - **comma 4:** Settings → **tesla** → **cooperative steering**.
   - **comma 3X:** Settings → Vehicle → Tesla → Cooperative Steering.
   - **Remotely:** the **sunnylink** settings page, Vehicle → Tesla Settings.
2. Optionally set **MADS Screen Button** (Off / 3 / 4 / 5 fingers; default Off, **5 recommended** — the count
   is a minimum, so 3 also fires on map-zoom and climate gestures). On the comma 4 it's Settings → tesla →
   mads screen button (shown as 3+ / 4+ / 5+ fingers; Off sits behind a slide-to-confirm). This setting
   only appears on cars wired with the deprecated Tesla harness.
3. Optionally set **Right Scroll Wheel Tilt Left** and **Right Scroll Wheel Tilt Right** on the **sunnylink** settings
   page, Vehicle → Tesla Settings: Off / Driving Personality / MADS (default: left = Driving Personality, right =
   MADS). Driving Personality needs openpilot longitudinal control. Like the screen button, the tilts need the
   deprecated Tesla harness, and the car's own tilt action still happens. With a tilt set to MADS (and MADS on) the
   panda also watches the steering-wheel switch signal: if it stops for more than a second, openpilot disengages
   completely, steering and speed control both. With the MADS Screen Button Off, keep a tilt on MADS: with neither,
   MADS has no button, so the next drive forces Steering Mode on Brake to Disengage and Unified Engagement Mode on,
   and turning a button back on does not restore your previous MADS settings.
4. The settings are read at car-init, so they take effect on the **next ignition / drive cycle**.
5. On the comma 4, optionally turn on **vtb hud** (Settings → tesla, or sunnylink): on drives with cooperative
   steering enabled, a small onroad readout shows the inertia-comp mode, J, fit progress and the MADS finger minimum.
   (The comma 3X shows the same readout in its Developer UI.)

Full enable steps, the algorithm deep-dive, the safety model, and the tuning guide:

- **In-repo reference:** [`docs/COOPERATIVE_STEERING.md`](docs/COOPERATIVE_STEERING.md)
- **Project wiki:** <https://github.com/FeistyFinn/sunnypilot/wiki>

## 🧠 Big model via jetlink (experimental, iOS device link by default)

The comma 4 drives on openpilot's small driving model. [jetlink](https://github.com/zoompilot/jetlink) (MIT, from the
zoompilot fork) runs the big model on a host plugged into the comma's USB-C port, and this fork carries a minimal port
of it for the default driving model. On a new install the link defaults to the **iOS device** link (a device that ran an earlier build keeps its stored setting), which holds the USB-C port (ADB off) and waits for a supported iOS device. Pick **Off** if you do not use jetlink or you use a custom driving model: then none of it runs, and ADB can be turned back on (Settings → developer).

- **Device:** the comma 4 only. jetlink runs on the comma 4 only, and the setting does nothing on any other device.
- **Hosts:** a supported iOS device running the Jetlink app (a TestFlight beta) on the **iOS device** link, or an
  Apple silicon Mac running Jetlink for Mac on the **usb** link. Other hosts jetlink supports also use **usb**, but are
  untested here. jetlink's Wi-Fi link is disabled in this build. Set up the host with jetlink's own guides
  ([iOS](https://github.com/zoompilot/jetlink/blob/v0.11.2/docs/iphone-app.md),
  [Mac](https://github.com/zoompilot/jetlink/blob/v0.11.2/docs/macos-app.md)), skipping only their zoompilot install
  and Jetlink setting steps: still open the app (on an iOS device, allow **Local Network** access), connect the cable
  and wait for **Connected over USB 3**. The wiki page below walks through it.
- **Change it (offroad only):** comma 4 → Settings → **jetlink** → link: **iOS device / usb / off** (param
  `JetlinkLink` 2 / 1 / 0; default 2 on a new install). It needs the default driving model: a custom (tinygrad) model makes it unavailable. While
  the link holds the USB port, ADB is turned off.
- **Switching:** the small model drives until the big one is ready, and the switch happens only while nothing is
  engaged (as the driving model last saw it: an engagement in the same fraction of a second can still catch the switch,
  and is not disengaged for it). Disengage fully, MADS included, to switch, then wait out **Big Model Loading** until
  **Big Model Ready** chimes. MADS turned on during the load waits paused, and resumes when the load ends, unless
  something else also refuses it.
- **Safety:** if the link drops or lags while openpilot **or MADS steering** is in control, this fork alerts **Big
  Model Link Lost** and disengages (a 3 s soft disable), then refuses to engage for a few seconds while the small model
  restarts. **During those 3 s the restarted small model is still steering, from an empty history: on a curve it can
  steer too little and run wide for a second or two, so take over at the alert.** A paused MADS ends too, with an
  alert: nothing steers again until you re-engage. jetlink's own default keeps steering on the restarted small model
  without disengaging; this fork disengages instead. Start on gentle roads.
- **iOS device link and Wi-Fi:** the iOS device link runs a small private network over the USB cable (its addresses
  are in jetlink's [installation reference](https://github.com/zoompilot/jetlink/blob/v0.11.2/docs/installation-reference.md#custom-usb-integrations)).
  If the comma's Wi-Fi network uses jetlink's iOS link subnet, the two clash: while parked on that network the link is
  held off by itself (your choice stays iOS device, the panel says **held**) and comes back at the next stop, once the comma is off that network. A
  drive that starts on that network runs the small model.
- **Versions:** the comma and the host app must speak the same jetlink link protocol; this build pins jetlink
  **v0.11.2**. Turn off automatic updates for the Jetlink app in TestFlight so it does not move ahead of the comma,
  and update both together when jetlink's release notes say the protocol changed. TestFlight builds expire after 90
  days: if the matching build expires or is no longer offered, the iOS device link stops until this build moves to a
  jetlink release that matches the app. Meanwhile use the usb link with a Mac, or leave the link off.
- **sunnylink** shows the link's status read-only, and cannot change the setting.

Details, the status icon and troubleshooting:
[Big Model via Jetlink](https://github.com/FeistyFinn/sunnypilot/wiki/Big-Model-via-Jetlink) on the wiki.

## ⚠️ Safety

**VTB is steering actuation. This is alpha research software, and you are the last line of defense.**
Every command is bounded by the Tesla **panda safety model**, which keeps three independent disengage
paths live (EPS hands-on level, a hard-yank torsion-bar torque limit, and an EPS angle-rate fault) and
clamps the commanded angle and its rate to the safety envelope. Read the
[Safety Model](https://github.com/FeistyFinn/sunnypilot/wiki/Safety-Model) wiki page and
[`docs/SAFETY.md`](docs/SAFETY.md) before driving, and validate the build in an empty lot first.

## 📚 Documentation

| Where | What |
| --- | --- |
| This README | Orientation — what the fork is and how to turn it on. |
| [`docs/COOPERATIVE_STEERING.md`](docs/COOPERATIVE_STEERING.md) | Canonical in-repo technical reference (physics, integration, safety, params, tuning). |
| [Project wiki](https://github.com/FeistyFinn/sunnypilot/wiki) | Expanded user + developer guide, MADS details, and FAQ / troubleshooting. |

---

# Built on sunnypilot

The sections below are from upstream sunnypilot, which this fork is built on.

![](https://user-images.githubusercontent.com/47793918/233812617-beab2e71-57b9-479e-8bff-c3931347ca40.png)

## 🌞 What is sunnypilot?
[sunnypilot](https://github.com/sunnyhaibin/sunnypilot) is a fork of comma.ai's openpilot, an open source driver assistance system. sunnypilot offers the user a unique driving experience for over 300+ supported car makes and models with modified behaviors of driving assist engagements. sunnypilot complies with comma.ai's safety rules as accurately as possible.

## 💭 Join our Community Forum
Join the official sunnypilot community forum to stay up to date with all the latest features and be a part of shaping the future of sunnypilot!
* https://community.sunnypilot.ai/

## Documentation
https://docs.sunnypilot.ai/ is your one stop shop for everything from features to installation to FAQ about the sunnypilot

## 🚘 Running on a dedicated device in a car
First, check out this list of items you'll need to [get started](https://community.sunnypilot.ai/t/getting-started-using-sunnypilot-in-your-supported-car/251).

## Installation
This fork is installed by URL / branch, not from sunnypilot's recommended-branch list — see the wiki
[Overview & Enable](https://github.com/FeistyFinn/sunnypilot/wiki/Overview-and-Enable) page. For the
base sunnypilot setup, refer to the community forum for [installation instructions](https://community.sunnypilot.ai/t/read-before-installing-sunnypilot/254), as well as a complete list of [Recommended Branch Installations](https://community.sunnypilot.ai/t/recommended-branch-installations/235).

## 🎆 Pull Requests
We welcome both pull requests and issues on GitHub. Bug fixes are encouraged.

Pull requests should be against the `vtb-port` branch.

## 📊 User Data

By default, sunnypilot uploads the driving data to comma servers. You can also access your data through [comma connect](https://connect.comma.ai/).

sunnypilot is open source software. The user is free to disable data collection if they wish to do so.

sunnypilot logs the road-facing camera, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera and microphone are only logged if you explicitly opt-in in settings.

By using this software, you understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.

## Licensing

sunnypilot is released under the [MIT License](LICENSE). This repository includes original work as well as significant portions of code derived from [openpilot by comma.ai](https://github.com/commaai/openpilot), which is also released under the MIT license with additional disclaimers.

The original openpilot license notice, including comma.ai’s indemnification and alpha software disclaimer, is reproduced below as required:

> openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.
>
> Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.
>
> **THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
> YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
> NO WARRANTY EXPRESSED OR IMPLIED.**

For full license terms, please see the [`LICENSE`](LICENSE) file.

The licenses in this tree, and the files this fork adapted from zoompilot under the MIT License, are listed in [`NOTICE.md`](NOTICE.md).

## 💰 Support sunnypilot
If you find any of the features useful, consider becoming a [sponsor on GitHub](https://github.com/sponsors/sunnyhaibin) to support future feature development and improvements.


By becoming a sponsor, you will gain access to exclusive content, early access to new features, and the opportunity to directly influence the project's development.


<h3>GitHub Sponsor</h3>

<a href="https://github.com/sponsors/sunnyhaibin">
  <img src="https://user-images.githubusercontent.com/47793918/244135584-9800acbd-69fd-4b2b-bec9-e5fa2d85c817.png" alt="Become a Sponsor" width="300" style="max-width: 100%; height: auto;">
</a>
<br>

<h3>PayPal</h3>

<a href="https://paypal.me/sunnyhaibin0850" target="_blank">
<img src="https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif" alt="PayPal this" title="PayPal - The safer, easier way to pay online!" border="0" />
</a>
<br></br>

Your continuous love and support are greatly appreciated! Enjoy 🥰

<span>-</span> Jason, Founder of sunnypilot
