# Kettlebell trainer

A phone workout timer and form guide for kettlebell training. Static files, no build step, no server.

- `index.html`: the whole app
- `sw.js`: offline support
- `body/`: the 3D figure. The body shape and skeleton come from [MakeHuman](https://github.com/makehumancommunity/makehuman) (CC0). The muscles, poses and drawing code were made for this app.
- `track/`: body tracking with [MediaPipe Pose](https://github.com/google-ai-edge/mediapipe) (Apache 2.0). It runs on the phone.
- `version.json`: what the in-app update button checks

To release a change, raise `BUILD` in `index.html` and `build` in `version.json` to the same number, then push.

Adding a workout from a video calls the Claude API with a key the user enters. It is kept in that browser only, never in this repo.

Workouts, the log and video clips stay in the browser on each device. Deleting the Home Screen app deletes them.
