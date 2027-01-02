# Steady Kilo: gains worked out from a model that matches him

## The goal (fixed)
Kilo's model predicts how he moves, and his feedback gains are worked out from that model instead of picked by hand. We measure the real Kilo to make the model more accurate, and use the better model to make better gains. Over time, the error goes down.

## What's next (kept current)
- **Now:** a build is ready for Kilo (steps in Todoist). Meanwhile: stop him thinking he's lost when he turns his head. Two causes found: his motion sensor reads a little wrong for a while in some runs, and his neck turns about a degree off from his model. The first has a fix, but the review found two faults in it, so it's being mended. The second needs a short measuring session with him.
- **How it fits:** a detour. He wouldn't explore; once a safe build is ready we go back to the main plan.
- **Needed from you:** a run with the new build, on free floor only (steps in Todoist). A short session to measure his neck, which I drive over the network cable. Any time: weighing him, the walks on free floor and the pushes (all in Todoist).

- [x] Score how well the simulator predicts his rocking (`make steady`)
- [>] Detour: get him exploring
  - [x] His map no longer shrinks to nothing
  - [x] The reviewer's fixes: table corners, head and floor numbers, deleting from the card
  - [x] Moved by a hand, he no longer trusts floor he knew before (still open: a slide while he walks)
  - [x] After a tumble he starts a fresh piece of map and explores from there (most times; on a floor that gives no echo he sometimes stays put)
  - [x] What he sees while he is held stays out of his old map (not always, when he's carried level into another room)
  - [x] A new review, then a build for the card
  - [>] Stop him thinking he's lost when he turns his head (known-gaps 671)
- [ ] Make the simulator rock the way he does: what it leaves out, then sensor delay and noise
- [ ] A recovery test, the same small lean on Kilo and in the simulator
- [ ] Choose the first new balance gains with it
- [ ] Measure the real Kilo and improve the model
- [ ] Try old gains against new on the floor

Known so far: the simulator tells nearly all of his slow crawl's rocking, but little of the walk's and the trot's, and its balance corrects about half as much as his. So its gains can't be trusted yet. There is no recovery score until a known disturbance is recorded.

This section answers "what's next?", and the panel beside the chat (`/hud`, kept in `.claude/skills/kilo-hud`) shows its list as it stands in the file. Change "Now" and the marks (`[x]` done, `[>]` in hand, `[ ]` to come) as the work moves, in plain words, and commit them with the step they describe.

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
