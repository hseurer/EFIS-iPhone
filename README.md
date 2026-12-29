# EFIS / HSI for iPhone

**Experimental. Not certified. Never use it as a primary, backup or sole reference.**
The flight core is tested in simulation. The app has not yet been compiled with Apple's tools or run on an iPhone.

Needs iOS 15 or later. Portrait only. Track strip across the top, then attitude, with the HSI below, all always visible.
The strip (HDG M) is magnetic heading from the phone's compass. The HSI (TRK M) is GPS track. In a crosswind they
differ by the wind correction angle, which is normal.

## Build and install from a Windows PC

Apple's compiler only runs on a Mac, so GitHub lends you one for a few minutes.

1. Make a free account at github.com, then a new **public** repository (public ones build free).
2. Unzip this package. On the repository page choose **uploading an existing file** and drag in everything
   inside the folder, including `.github`. Press **Commit changes**.
3. Open the **Actions** tab. "Build iPhone app" runs by itself. When it shows a green tick, open it and
   download **EFIS-ipa** at the bottom. Unzip it to get `EFIS.ipa`.
   If it shows a red cross, copy the error text to Claude.
4. On the PC install iTunes (from apple.com, not the Microsoft Store) and Sideloadly (sideloadly.io).
5. Connect the iPhone by USB, drag `EFIS.ipa` into Sideloadly, enter an Apple ID, press Start.
   Sideloadly is not made by Apple, so consider a separate Apple ID for it.
6. On the iPhone: Settings > General > VPN & Device Management > trust your Apple ID.
   Then Settings > Privacy & Security > Developer Mode > on, and restart.

With a free Apple ID the app stops opening after 7 days; repeat step 5 to renew it. A paid Apple Developer
account makes it last a year. Renew before a trip, and never depend on it.

On a Mac with Xcode: run `./build.sh`.

## First use

1. Allow Location (While Using, Precise on) and Motion.
2. Fix the phone in a rigid mount, upright, facing you. Leaning back is fine; the filter allows for it.
3. Aircraft in level-flight attitude, engine off: MENU > Set level > Start, and keep still 3 seconds.
   **Do this again every time the phone or mount moves.** There is no way for the app to notice.
4. Taxi above about 14 kt once. The filter then learns its direction and full protection starts.

## Compass

* Keep magnets away: no MagSafe or magnetic mounts, magnetic cases or speakers nearby. They can cause large errors.
* If iOS shows its calibration screen, take the phone out of the mount and follow it, then remount and Set level.
* Check it like any compass: on known headings, all round the circle, with engine, radios and lights on.
* MENU > Compass offset corrects a constant error, by hand or by matching GPS track while taxiing straight. It
  cannot correct an error that changes with heading; if you see that, move the phone.
* Amber dashes: no usable reading, or a field no compass should see. Amber number: iOS rates its accuracy low.
  A steady nearby magnet can still give a wrong heading in white.

## Controls

| Touch | Result |
|---|---|
| Attitude: slide up or down | brighter or dimmer |
| MENU, or hold the attitude | level, realign, pitch trim, compass offset, true/magnetic, units, haptics, diagnostics |
| HSI: turn the compass ring with a finger | heading bug, 1 degree clicks; fives when spun fast |
| + and - | bug by 1 degree; hold for fives |
| HSI: hold the centre | bug to present track |
| HSI: tap the centre, or CDI | CDI on or off |
| Waypoint box | Direct-To |

Direct-To opens over the HSI so the horizon stays visible. Three buttons at its top choose **Airports**, **VORs** or **Waypoints**;
each has its own list of the 50 nearest and its own search. Type an identifier or part of a name, or a position: `45.540 -122.950` or `45 32.4 N 122 57.0 W`.

Waypoints has a second row, **All / VFR / IFR**. VFR waypoints are the charted ones whose names start with VP. IFR is everything
else the FAA names: RNAV waypoints, reporting points, NRS grid points, military and radar fixes. Search them by identifier.

VORs are flown by GPS to the station's position. The app does not receive the VOR signal; the frequency is shown
so you can tune a radio. Courses use today's magnetic variation, so they can differ a few degrees from the
station's charted radials.

The phone's battery is at the top right: percent, green level (red at 20% or less), and a bolt while it is plugged in. Since iOS 17
Apple gives apps the level only in steps of 5%, so it can differ a little from the phone's own status bar.

## Chart page
Swipe left or right on the attitude display, or in from the screen's edge, to change between the HSI and the chart. MENU has it too.
Swiping across the compass ring still turns the heading bug.

| Button | Does |
|---|---|
| SECT / IFR | FAA sectional, or IFR enroute low |
| N UP / TRK UP | north up, or your track up |
| FULL / SPLIT | chart on the whole screen, or attitude above it |
| - + or pinch | zoom |
| CENTER | appears after you drag the chart; follow the aircraft again |
| waypoint box | Direct-To, as on the HSI |

The magenta line is the course from where Direct-To was started to the waypoint, the same course the CDI uses.

Charts are downloaded from the FAA's public map service as you look at them and kept on the phone. Before flying without a
signal, use MENU > Offline charts > Store charts for this flight: both chart types, 15 NM each side of the course and 30 NM around both
ends (50 NM around you if there is no Direct-To). The service has its own bulk export switched off, so the app fetches ordinary map
squares, a few at a time, and only for your flight. The date under the buttons is when the FAA posted the charts. When a new set is
posted the stored ones are marked OLD CHART EDITION until they are stored again. No terminal area, IFR high or approach charts.

## Differences from the panel unit

* Built-in GPS gives about one fix a second instead of ten. Between fixes the filter's own velocity drives speed
  and track. A Bluetooth GPS that works system-wide on iPhone is used automatically.
* Climb rate uses the phone's pressure sensor, which feels cabin vents and windows.
* Phones shut down or dim when hot. Keep it out of direct sun, and use power from the aircraft.
* A phone in a flexible mount shakes. MENU > Diagnostics shows vibration; keep it under about 3 m/s2.
* If you switch to another app, attitude stops. On return it needs about 2 seconds to realign.

## Simulated accuracy (same flight as the panel unit, phone-like sensor, engine vibration)

| Case | Roll rms / max | Pitch rms / max |
|---|---|---|
| 1 fix a second, 0.3 s late | 0.6 / 2.2 deg | 0.8 / 3.6 deg |
| Fixes 0.8 s late | 0.6 / 2.3 | 0.8 / 3.9 |
| GPS smoothed by 0.5 s | 0.9 / 3.7 | 1.0 / 4.4 |
| Double vibration | 0.7 / 3.0 | 0.9 / 3.5 |
| 60 s GPS loss in a turn | 0.6 / 2.3 | 0.9 / 3.6 |
| Three other random flights, worst | 0.8 / 2.6 | 1.1 / 5.1 |
| No GPS for the whole flight | 6.6 / 16 | 4.9 / 14 |

Compass heading in the same flight: 1.7 degrees rms, 8 worst (in a climbing turn). With an uncorrected 3 microtesla
disturbance from the aircraft: 6.4 rms, 12 worst.

## Files

`Core/` attitude filter, navigation, drawing, touch (C, no iOS calls). `App/` iPhone layer. `Resources/` icon,
airport and magnetic data. `test/` PC tests: `gcc -D_GNU_SOURCE test/touch.c Core/*.c -lm -o t && ./t`.

Airports (16,606): OurAirports, public domain, December 2026.

Waypoints (67,582, of which 673 VFR) and 819 of the 985 VORs: FAA 28-day NASR data effective 2026-10-29, as repackaged by the npm
packages `@squawk/fix-data` 0.8.1 and `@squawk/navaid-data` 0.8.2 (MIT licence, Neil Cochran). The other 166 VORs are Canadian and
Mexican, from OurAirports. The FAA revises this data every 28 days; the date in use is on the diagnostics page. Coverage is the US plus
some fixes in Canada, Mexico, the Caribbean and the Pacific. Unnamed computer navigation fixes (CNFs) are left out.

None of this is an approved navigation database. `test/make_db.py` rebuilds it; its header says how. Variation: WMM2025.
Font: B612, SIL Open Font License.
