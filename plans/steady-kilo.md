# Steady Kilo: gains worked out from a model that matches him

## The goal (fixed)
Kilo's model predicts how he moves, and his feedback gains are worked out from that model instead of picked by hand. We measure the real Kilo to make the model more accurate, and use the better model to make better gains. Over time, the error goes down.

## What's next (kept current)
- **Detour, first:** he explores without a step, because he thinks he is lost whenever his head turns (known-gaps 671). Then an independent review, and a build for Kilo.
- **Now:** stage 2, the honest simulator. First find what it leaves out of his walking rock, then add the sensor's delay and noise.
- **Then:** the recovery test, the same small known lean on Kilo and in the simulator, which the first gains (stage 3) are chosen on.
- **Needed from you:** weighing him, the walks on free floor and the pushes, all in Todoist, for stage 4. They can happen any time.
- **Known so far:** `make steady` prints the prediction and steadiness scores. The simulator tells nearly all of his slow crawl's rocking, but little of the walk's and the trot's, and its balance corrects about half as much as his. So its gains can't be trusted yet. There is no recovery score until a known disturbance is recorded.

This section answers "what's next?". Whoever finishes a step updates it in the same commit, so it is right on both machines.

## How we can tell it's working
Three scores, on runs the model has not learned from. They show direction; a round that doesn't improve them still teaches us something.
- **Prediction:** how far his real tilt is from the predicted tilt, compared with simply guessing his average tilt.
- **Recovery:** after a small known disturbance, how far he leans and how long he takes to settle, on Kilo and in the simulator.
- **Steadiness:** how far he strays from the plan in ordinary walks and stands.

## Principles
- Work out a gain from a wanted response speed, a damping and his measured delays.
- Predict first; feedback corrects only what is left over.
- Use the model we have now, and improve it as measurements arrive. Don't wait for a perfect one.
- Body facts come from measurement. An estimate is labelled as one until then.
- Prefer changing one loop at a time, compared with the old one on the same test.
- Safety cut-offs, time limits and his style are not gains, and stay as they are.

## What becomes a calculated gain
1. Balance: the main strength and damping, a new slow trim for steady leans, and the predicted walking sway as its reference.
2. Walking straight: already has this form; correct the body facts it uses.
3. Steadying a walk: foot placement in proportion to lean, if the recordings show it is worth it.
4. Distance guard: slowing smoothly. Optional, and only with your yes, since it changes his behaviour.

## Stages
1. **Baseline.** Get the three scores as he is now. Check whether a full simulated walk repeats a recorded one.
2. **Honest simulator.** Add sensor delay and noise, then servo slack and strength limits.
3. **First gains.** Put balance in the new form and use the simulator to choose its values, allowing for what we don't yet know about his body.
4. **Measure him.** Weigh him and find his balance point; time his servos; record small known leans and how he settles; walk and trot at two speeds.
5. **Refit.** Update the model from those runs and recalculate the gains.
6. **Try it on the floor.** Old gains against new, same moves, same session.
7. **Go round again** from stage 4 as needed, then move to the next loop.

## Staying on track
- Deep dives into runs and bug fixes are part of the work. Afterwards we come back to "What's next".
- Other problems we find go on the known-gaps list, so they are neither lost nor in the way.
- Each run is worth a question beforehand and a short answer afterwards: what it told us about the model or the gains.
- The goal changes only when you say so. The steps can change as we learn.
