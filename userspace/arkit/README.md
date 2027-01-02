# Hands and the head for apps

`arkitd.m` stands in for Apple's `arkitd`, which cannot run on the puck (it waits for camera hardware that is not there). It uses the server classes
of Apple's own ARKitDaemon.framework, so apps use ARKitSession, HandTrackingProvider and WorldTrackingProvider as on any device.

- The hand tracker (`../hands`) finds the joints, `../glassesd` puts them in the room and writes them to `handspace.h`'s memory, `arkitd.m`
  hands them to each app that asked and was allowed: 90 updates a second, moved on between the tracker's results.
- An app can ask for its hands in three ways. `anchorUpdates` and `latestAnchors` take our joints as they are. `handAnchors(at:)`, which games with a
  renderer of their own use, predicts inside the app from a third message with the angles of Apple's own hand model, which we do not have: such apps
  got hands that are never tracked. `scripts/add-clock-fixups.py` sends that question to the function behind `latestAnchors` (six words in
  ARKitCore's `ar_hand_tracking_provider_query_anchors_at_timestamp`). The joints are those of now, not of the time asked for.
- visionOS asks its own question before an app gets hands. An app gets them only while it has an ImmersiveSpace open.
- An app's origin is where visionOS puts its space: at the wearer's feet when it opens, and anew when they recenter. backboardd's library
  (UniXNU-axrpuck, `xr/AxrpuckOrigin.h`) reads it there, and it comes along with the joints.
- The head: `queryDeviceAnchor(atTimestamp:)` asks Apple's prediction service over a channel of its own and waits for the answer. The service's
  predictor computes on hardware that is not there, so `arkitd.m` replaces the one method that reads the questions. `../glassesd/headfeed.c` writes
  where the head was, for the last second, to `headspace.h`'s memory; an answer is taken from there, or carried on by up to 0.1 s with the
  head's speed for a picture that will only be lit then. World tracking itself is then only a connection that says yes.
- The head is only for installed apps. visionOS's own programs find both services absent, as before: backboardd asks for things nobody here can do.
- `arhand.h` turns our joints (OpenXR's order and axes) into ARKit's.
- `answer.h`: all other services say that they are absent, but answer every question. Clients wait forever for a missing answer.

Not there: world anchors (an app that adds one gets an error), planes, meshes, and the withdrawal of data from apps in the background.

`build.sh` builds and tests it; `probe/` is a small app that shows what ARKit gives. The hand tracker's made-up hand
(`../hands/build.sh madeup`) tests it all without anyone wearing the glasses.
