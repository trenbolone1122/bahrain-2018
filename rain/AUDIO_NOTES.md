# Water demo sound: notes and sources

`rain/bts.wav` is an authored sound for a simulated wet track, not a recording of these cars or of a wet race.
It has no broadcast audio, voices or music. It runs 6.4 s (320 frames at 50 fps, 307,200 samples), 24-bit, 48 kHz stereo.

No on-screen credit is required: the engines are generated and every recording is CC0.

## New recordings (both CC0)

- Tyre hiss on a wet road: "Passing Car (Wet road)" by Breviceps, https://freesound.org/people/Breviceps/sounds/462862/
- Splash and droplet texture: "Water Puddle Splash" by cookies+policy, https://freesound.org/people/cookies+policy/sounds/563021/
- Licence: https://creativecommons.org/publicdomain/zero/1.0/

Both were taken from the site's MP3 previews. They are used in short, overlapping pieces as texture. Neither is labelled as a racing car.

In `bts.wav`, the two on-screen control ticks use the film's existing gear lever clack, "VEHMisc_Car gear shift lever_CS_USC.wav" from SSE Library VEHICLES (CC0),
https://archive.org/details/SSE_Library_VEHICLES. Sources for the dry sound are in `../AUDIO_CREDITS.md`.

## How it follows the picture

- Speed: the picture's own ramp, 1 to 0.38 and back to 1, over frames 39-81 and 245-287.
- Start and end: the finished film's sound, at a lower level. It crosses into the slow section at 0.50-0.80 s and back at 5.72-6.00 s.
- Slow section: the engines of cars 44, 31, 27 and 14 are generated again on the slowed clock with the film's onboard settings. No finished audio is stretched. Engine pitch falls to about 65 %, not 38 %, which is an artistic choice.
- Wetness: the same curve as the picture, frames 55 to 188 (1.10 to 3.76 s). Water opens slightly earlier in the left ear, following the vertical line.
- Water position: car 44's front tyres on each side, plus spray from cars 31 and 27 at their drawn distance and direction.
- Ticks: 1.10 s and 3.76 s. Adding `noticks` after an output path leaves them out.

## Second version, `bts2.wav`

Same recordings, length and timing as `bts.wav`. Changes made after a listening evaluation:

- Spray is 4.5 dB lower against the dry opening, and the engines barely step back, so the two are about level at 3.8-5.0 s.
- The water climbs steadily while the line crosses, and its surges are held to about a quarter of their size.
- The return to speed has a smaller rise in level. Engine pitch in the slow section is about 71 %, so it has less far to climb.
- Both ticks are removed.

## Third version, `bts3.wav` (engine first)

Same recordings, length and timing. Changes from `bts2.wav`:

- Spray follows about 10 dB under car 44's own engine from the moment the track is fully wet (3.76 s) to the end. While the line crosses it climbs from silence.
- The dry sound is generated for the whole shot, with the film's onboard settings and tone. Nothing is taken from the finished film, because its last part here carries a floor-scrape noise that belonged to the sparks in the dry picture. `bts.wav` and `bts2.wav` contain that noise from about 5.7 s.
- No floor scrape, exhaust cracks, droplet hits or ticks.

## What is invented

The loudness and tone of the water, its surges, the sheets of spray passing the microphone, the drops on the halo and helmet,
and how far the engines step back in the slow section. Fine droplet noise is generated.

## Rebuilding

Run `bash sound.sh` from the repository root. The production mix is `bts3.wav` in `build/audio/mixes`.
