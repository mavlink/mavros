^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mavros_px4_events
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.18.0 (2026-12-12)
-------------------
* Merge pull request `#2396 <https://github.com/mavlink/mavros/issues/2396>`_ from mavlink/fix/px4-events-test-geoid-skip
  px4_events: test: skip plugin tests without geoid dataset
* px4_events: test: skip plugin tests without geoid dataset
  The plugin test has its own TestUAS fixture, which had no geoid guard.
  On the ROS build farm the egm96-5 dataset is not installed, so SetUp()
  threw from the UAS constructor and TearDown() then dereferenced the null
  vehicle: the binary crashed and produced no result file, which kept the
  Hdev job unstable.
  Skip from the fixture constructor when the dataset can't be loaded, as
  mavros/test/test_geoid_dataset.hpp does, and link GeographicLib
  explicitly since the test now uses it directly.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* Merge pull request `#2372 <https://github.com/mavlink/mavros/issues/2372>`_ from AscendEngineering/fix/px4-event-processing-deduplication
  px4_events: remove cache processing duplication
* px4_events: timing and error catching improvements
* px4_events: logging improvements
* px4_events: release acquisition mutex during save
* px4_events: remove cache validation duplication
* px4_events: move metadata processing outside acquisition mutex (`#2370 <https://github.com/mavlink/mavros/issues/2370>`_)
  * px4_events: summarize skipped definitions
  * px4_events: move metadata processing outside acquisition mutex
  * use validation_uncertain\_ inside of cancel
  * preserve uncertain
  * Validate only when saving after the staleness check
  * timing improvements
  * removed log_skipped_definitions from event_mutex, updated wording
  * clear bytes after moving
  * skipped_definitions no longer retained
  * remove duplicate staleness guard
  * Test cleanup
  * Docs update
  ---------
  Co-authored-by: Sean Hickey <sean@ascendengineer.com>
* px4_events: add optional PX4 event decoding plugin (`#2359 <https://github.com/mavlink/mavros/issues/2359>`_)
  * Skeleton intilization
  * Local Mode + Discovery
  * WIP: Auto
  * Auto decoding and Cache
  * Moved libevents into a vendor subdirectory
  * Builds + Testing for new package
  * Wired docs into gendoc generator
  * Remove MIT license
  * Fixed small doc mistake
  * Removed FTP code
  * Fixed failing CI/CD in Humble
  * docs: Updated README
  * mavros: preserve upstream FTP after rebase
  * Acqusition recovers after a dropped link during acqusition
  * Build succeeds for non-px4-events package when submodule missing
  * px4_events: enable link checks and addresses lint issues
  * docs: regenerate plugin references after rebase
  * Simplified XZ and metadata CRC code
  * Events focus on autopilot like Discovery
  * Warn once per event id
  * px4_events: continue upon bad event definition, skip and continue decoding rest of file
  * Align Versions
  ---------
  Co-authored-by: Sean Hickey <sean@ascendengineer.com>
* Contributors: Sean Hickey, Vladimir Ermakov
