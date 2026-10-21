# Washer final-minute and completion recognition

With registration enabled and the existing two-digit `hours` and `minutes`
ROIs, the reader recognises the washer's blank-leading single-digit minutes
using a recent multi-digit alignment. The ordinary full search remains strict.
The alignment expires after 30 minutes or changed sampling geometry.

An exact blank/E/n/d segment template recognises completion independently of
numeric decoding. A confirmed End returns `alignment_state: end`,
`end_detected: true`, active display, and null numeric values. End never becomes
numeric zero. The existing three-frame acquisition requires two agreeing End
observations before the cycle latch changes.

MQTT adds `cycle_finished` and the **Cycle Finished** discovered binary sensor.
The latch is stored in NVS only when it changes. Unknown/off frames and reader
restarts preserve it. A majority-confirmed valid positive duration clears it;
invalid minute ranges cannot start a new cycle. Non-washer configurations keep
the existing behaviour and do not get this discovery entity.

Native regression checks:

```sh
g++ -std=c++11 -O2 -Wall -Wextra -Werror tests/washer_recognition_test.cpp -o /tmp/washer-test
/tmp/washer-test
python3 tests/check_registration.py
```

The sibling `new_home` repository's
`investigations/washer-recognition/scripts/check-finish-corpus.py` replays the
ignored final-minute captures, actual lit-room End, blank displays and the
historical corpus through `tests/washer_replay.cpp`. Images are kept private
and are not included in Git.

Dark-room End currently has synthetic segment-pattern coverage only. Do not
claim physical dark-room validation until a real finish image is collected.
The integration and Waveshare timeout/dismissal package are documented in
`../new_home/homeassistant/washer-finished.md`. Build success and offline replay
do not establish physical deployment or a complete live cycle.
