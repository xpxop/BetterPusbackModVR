# Changelog

All notable changes to the BetterPushback VR fork
([xpxop/BetterPusbackModVR](https://github.com/xpxop/BetterPusbackModVR)).

The fork is based on upstream
[olivierbutler/BetterPusbackMod](https://github.com/olivierbutler/BetterPusbackMod):
`main` at `86c04e3` (the 1.16 beta) up to v1.16-vr.6, and
`fast-ground-handling` (v1.18 and later) from v1.18-vr.1 (`c20c029` since
v1.18-vr.2). Version
numbers are `<upstream version>-vr.<fork release>`. Every release ships
Windows (x64) and Linux (x64) builds; there is no macOS build.

Stand procedures are for flight simulation only. You are responsible for the
procedure you choose: check it against your ATC instructions and the rules of
your online network.

## [v1.18-vr.2] – 2026-12-24 (pre-release)

Synchronised with upstream `fast-ground-handling` (`c20c029`). The
pre-plan fixes from v1.18-vr.1 are now part of upstream
([#90](https://github.com/olivierbutler/BetterPusbackMod/pull/90)).

### Changed (upstream)
- Faster airport initialisation: a persistent airport and ramp catalog
  inside the plugin replaces the airport database startup path.
- Manual steering with the TEVY articulated towbar tug is stable in both
  directions.

### Fixed (upstream)
- The TEVY towbar tug gets enough room on the long approach to line up
  with the tow pin ("Towbar tug cannot reach the aircraft tow pin",
  [#92](https://github.com/olivierbutler/BetterPusbackMod/issues/92)).

### Fixed
- A route kept after a tug failure keeps its legacy route recall
  protection, so a saved route that was rejected for the current aircraft
  is not overwritten.

## [v1.18-vr.1] – 2026-12-23 (pre-release)

Synchronised with upstream `fast-ground-handling` (v1.18 and later
fixes, `d3a5ece`).

### Added (upstream)
- Fast Ground Handling: optional skipping of artificial waits and
  animations.
- Optional automatic pushback speed factors.
- Optional legacy route recall (position and heading cache, without
  gate-slot selection). When enabled, stand default procedures use the
  nearest stand on the airport map and may show a neighbouring stand's
  procedures; the setting's tooltip says so.
- TEVY articulated towbar tug with driver animation, and tug model
  selection stored per aircraft.
- Routes that exceed the aircraft's steering limits are rejected in the
  planner.
- Simplified Chinese translation and voices.
- Opt-in runtime pushback diagnostics.

### Fixed (upstream)
- Steering direction symmetry and route end reference point.
- Brake state during the Fast Ground Handling handoff.
- Recalled routes are projected at terrain height.
- Memory freed after reading the aircraft and doors configuration.
- Assertion after a plugin reload in the aircraft type check used by the
  Ground Operations panel.

### Fixed
- An accepted pre-planned route (including "use once") is kept when the
  tug is connected first, instead of requiring a new plan after the
  connection.
- An accepted route is also kept when a tug fails before connecting (for
  example "Towbar tug cannot reach the aircraft tow pin"), so the next tug
  request uses it. Tug failures are now logged.

### Changed
- Preferences window in tabs (upstream). The map planner settings
  ("Pushback planner view", "Auto-load stand default procedure") are in
  the User interface tab.
- The update check still uses this fork's releases.

### Known issues (fixed in v1.18-vr.2)
- The TEVY towbar tug can fail with "Towbar tug cannot reach the aircraft
  tow pin" (seen with the Zibo 737-800X; upstream issue
  [#92](https://github.com/olivierbutler/BetterPusbackMod/issues/92)).
  Workaround: select a lift tug, e.g. AST-3F, under Preferences >
  Settings related to the current aircraft > Tug model.

## [v1.16-vr.6] – 2026-12-05

### Fixed
- **Assertion when plugins are reloaded.** After reloading plugins (e.g. with
  DataRefTool's *Reload plugins*), BetterPushback could stop X-Plane with
  `assertion "0" failed: dataref "" has bad type 0 (bp.c:1738: &drs.onground_any)`.
  The check that decides whether to show the Ground Operations panel ran
  before its datarefs were set up; it now looks them up itself. Normal
  startup is unchanged. Thanks to X-Plane.org forum user **snagar** for
  reporting the bug. Also proposed upstream as
  [olivierbutler/BetterPusbackMod#77](https://github.com/olivierbutler/BetterPusbackMod/pull/77).
- **Update check.** It asked the original project for its latest release
  and compared the version text, so every fork build reported "update
  available". It now checks this fork's releases and only reports a version
  with higher version numbers.

### Changed
- The planner's update hint links to this fork's GitHub releases page
  instead of the SkunkCrafts Updater, which the fork does not use.

## [v1.16-vr.5] – 2026-11-28

### Fixed
- **No stand procedures at Bergen (ENBR).** The scenery names stands like
  `29 (Terminal 2)`, and matching only tried the whole name and its last
  word (`2)`). It now also tries the name without a trailing note in
  parentheses (`29`) and that name's last word
  (`Gate 12 (Schengen)` → `12`). Words inside the note never match, so
  stand 2's procedures do not appear at `29 (Terminal 2)`. ENBR now finds
  procedures for 45 of its 62 stands (the rest are helicopter, GA, de-ice
  or self-manoeuvring stands); no other Norwegian airport was affected.

## [v1.16-vr.4] – 2026-11-28

### Added
- **VATSIM Scandinavia procedures next to the official ones.** Every
  pushback route published on the
  [VATSIM Scandinavia wiki](https://wiki.vatsim-scandinavia.org/books/norwegian-airports-charts)
  is its own entry, named `VATSIM Scandinavia <wiki page date>: …` and
  listed after the AIP entries, even where both are the same:
  - ENGM: straight pushes to the stop bars plus all routes to release
    positions from the wiki maps.
  - ENVA: all routes on the wiki map (face north on H/J, onto W/Y, J1/J2,
    40L/41L).
  - ENZV: long pushes, DPSN 1/2 and pushes onto TWY L.
  - ENBR: straight pushes to the stop bars. The curved routes on the wiki
    map are not included.
  - ENTC, ENTO, ENCN, ENAL, ENAT, ENBO, ENEV, ENHD, ENKB: the wiki's
    "straight back unless ATC specifies" rule (length estimated).
- **Pilot responsibility note** above the procedure list in the map planner.

### Changed
- VATSIM entries are listed under their own heading, "VATSIM (online
  network, not official)".
- Up to 24 procedures per stand are listed (previously 8).
- README, user guide and `data/pushback_procedures/README.txt` explain
  official and VATSIM entries.

## [v1.16-vr.3] – 2026-11-28

Housekeeping release, no functional changes.

### Changed
- CDDL 1.0 section 3.3 contributor notices: files written for this fork
  carry "Copyright 2026 xpxop"; changed original files carry "Portions
  Copyright 2026 xpxop" below the unchanged original notices.
- The settings screen copyright line also lists xpxop.
- README: new section "Changes in this fork (xpxop)".

## [v1.16-vr.2] – 2026-11-28

### Added
- **Stand procedures for 13 Norwegian airports**, generated from the public
  AIP Norway (Avinor eAIP, AIRAC 2026-11-26):
  - ENGM Oslo: release points from AD 2.20 and the parking charts
    (189 entries), headings taken from the taxiway centreline lights.
  - ENTO Torp: the published pushback table with standard and alternative
    disconnect positions.
  - ENVA Værnes: published rules (face north on H or J, onto W/Y, J1/J2
    startup positions).
  - ENBO Bodø: straight pushes, as published.
  - ENZV, ENAL, ENAT, ENCN, ENEV, ENHD, ENKB, ENTC: straight pushes from the
    parking charts.
  - ENBR Bergen: straight pushes from the scanned AIP charts.

  Where the AIP publishes nothing, the push is straight back until the main
  gear reaches the start of the painted taxi-out (estimated length).
  Clearly named VATSIM Scandinavia wiki entries were added for ENGM, ENBR
  (stop-bar pushes), ENZV and ENVA stand 40L.
- **Offset taxi lanes** on the map: orange and blue lanes (apt.dat line
  types 90/91, e.g. EDDH, ENGM) are drawn in their colours and can be
  snapped to.
- **Taxiway name labels** on the map, from the airport's taxi route network.

### Fixed
- **Crash when clicking on the map** to add a segment (heading assertion in
  the snap-to-line code).
- **Stray taxi lines:** unpainted gaps in apt.dat line chains are no longer
  drawn as lines (e.g. at ENGM, EDDH, EDDF, ENBR).
- Negative ramp headings in apt.dat are handled.

## [v1.16-vr.1] – 2026-11-21

First release of the fork.

### Added
- **VR map planner.** Plan the pushback in a map window that X-Plane places
  in the cockpit, so the whole pushback works with a VR headset. The map is
  built from the active airport's `apt.dat` (pavement, taxi lines, runways,
  stands) and drives the same planner as the overhead camera. Choose the
  behaviour in *Preferences > Pushback planner view*: map in VR (default),
  always map, or always camera.
- **Stand default procedures.** Per-stand pushback recipes that work for
  every aircraft: save your own from the map planner, or add official ones
  as `data/pushback_procedures/<ICAO>.txt` (format in `README.txt` /
  `EXAMPLE.txt`). Optionally loaded automatically when the planner opens.
- **Crash reports.** The libacfutils crash handler is enabled; a crash
  inside the plugin writes a backtrace to `Log.txt`.
- Unit tests for the new modules (`tests/run_all_tests.sh`).

[v1.18-vr.1]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.18-vr.1
[v1.16-vr.6]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.16-vr.6
[v1.16-vr.5]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.16-vr.5
[v1.16-vr.4]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.16-vr.4
[v1.16-vr.3]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.16-vr.3
[v1.16-vr.2]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.16-vr.2
[v1.16-vr.1]: https://github.com/xpxop/BetterPusbackModVR/releases/tag/v1.16-vr.1
