# Bahrain sound: credits and sources

`data/bahrain.wav` is an authored reconstruction, not a recording of these cars. It contains no broadcast
audio, commentary, team radio, voices or synthetic speech. The reference clip was only measured, never mixed in.

## Credits the film must show

None for the current sound. Its engines are generated, and every recording in it is CC0.

## Recordings that need no credit (CC0)

- Gearbox knocks: sound 669623 by TheLittleCrow, https://freesound.org/people/TheLittleCrow/sounds/669623/
- Gear lever clack: "VEHMisc_Car gear shift lever_CS_USC.wav" from SSE Library VEHICLES, https://archive.org/details/SSE_Library_VEHICLES
- Exhaust cracks: "runrevstop.wav" by escortmarius, https://freesound.org/people/escortmarius/sounds/141526/
- Pass turbulence and scrub: "Moscow Raceway GT Race sounds" by Walking.With.Microphones, https://freesound.org/people/Walking.With.Microphones/sounds/556039/
- Pass turbulence and scrub: "Trackside at Goodwood" by richwise, https://freesound.org/people/richwise/sounds/477658/
- Road and wind noise: "Cars - truck interior while driving 2 (loud).wav" by jodybruchon, https://freesound.org/people/jodybruchon/sounds/519577/
- Licence: https://creativecommons.org/publicdomain/zero/1.0/

The last four were taken from the site's MP3 previews. Steady tones were filtered out of the pass and road recordings,
which are used only as noise texture. None of the added recordings is labelled as Formula 1.

## Data behind the timing

- Car positions, speeds, gears, revs, throttle and braking come from the picture's own car tracks in `apex/bh_motion.cpp`. They are an authored reconstruction fitted to footage and timing gaps.
- Car 44's braking gears: read from its wheel display in the clip, first new-gear frames 1332, 1347, 1360, 1370, 1382 and 1402.
- Check only: car 44's engine pitch in the replay was compared with the modelled revs.
- Clock: `analysis/bh_clock.py`, which reads `apex/bh_camera.h`. The sound skips the same 5.5 frames of race time at frame 306 as the picture. Car 44's engine in the replay is rendered on the replay's own clock. For the rival cars heard from on board, the picture's four late one-frame corrections are spread into a gentle drift, so their pitch stays steady.

## What is modelled or invented

- Modelled: motion between the fitted readings, every car's revs, throttle and braking, and all gears except car 44's six downshifts. These are not measured race telemetry.
- Modelled: the engine sound, one firing at a time, for a 90-degree V6 with three crank pins. The 2018 rules require that layout (https://www.fia.com/file/64927/download/20785, articles 5.1.7 and 5.1.10). The 90/150-degree firing gaps are inferred from it, not confirmed for these engines.
- Invented: the differences between the cars' engines, their pulse shapes and noise levels; how each cylinder's sound reaches the onboard microphone, and the wind gusts that overload it; where and how loud the exhaust cracks, scrub, wind, barrier echoes and floor scraping play; the crowd noise bed; and the microphone positions.
- Eight background cars (2, 8, 9, 11, 18, 28, 35 and 55) follow their own drawn paths but borrow a main car's engine sound, held within 12 % of its own pitch. A car more than 450 m from the microphone is left out.

## Rebuilding

Run `bash sound.sh`. The picture's own paths and camera model drive the synthesis.
The dry film uses the softer master: one short exhaust crack at 9.74 s is attenuated above 5 kHz.
The finished soundtracks are supplied so the renderer and editor can run without a separate mix session.
See [water sound notes](rain/AUDIO_NOTES.md) for the wet take.
