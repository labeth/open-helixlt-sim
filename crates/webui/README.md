# webui

The web front end of the unit: one self-contained page (`src/index.html`: LCD, LED rings, a
drawn front panel with every input, audio, Web MIDI, an instrument for the guitar input) and a
small HTTP + WebSocket server for it, with no dependencies. Used by `helixlt-sim run --web`
(the exact simulator) and by native front ends such as the firmware's UX mode. The protocol is
in the crate docs; user documentation in `docs/user-guide.md` §10.
