# Remote keys and eye signals

The code is the definition: the key table in `kernel/mind/remote/keys.cpp`,
what each key does in `kernel/mind/remote/remote.h`, the signals in
`kernel/mind/signal/signal.h`.

## Keys

Keys are named by grid: columns A, B, C from the left, rows 1 to 7 from the
bottom. B7 is the top middle key.

|   | A | B | C |
|---|---|---|---|
| 7 | rest (sleep) | faster | explore |
| 6 | turn left / steer left | stand, and stop | turn right / steer right |
| 5 | random mode | slower | calibration posture |
| 4 | trot | crawl | walk |
| 3 | hi (wave) | table | handshake |
| 2 | scratch | kick | come here |
| 1 | rear up | get up | nothing |

A key press always acts, or the eyes flash the refused signal and the log
says why. A held key's repeats are ignored. What became of each key is
recorded, and `kilo log --host` shows it as it happens, with the reason.

**A key sets what he should end up doing.** The newest key wins. Whatever
he is doing, he goes there from where he is:

- a trick or a walk under way ends the safe way first (a walk's planned
  stop, a trick's way back or landing); the recording says a key replaced it;
- on a side or his back, he gets up first, with the same checked get-up he
  does by himself (it waits until he lies still), then does what was asked.
  On his nose or tail there is no get-up: the key is refused;
- sitting or resting, a walk, the rear-up or come here stands up first;
- then the key's own move.

A key pressed while an earlier one is still on its way replaces it: only
the last is done, and the log says each earlier one was replaced. (A
speed or turn key after a walk's key changes the walk instead.) The same
key again while its move is on its way or playing changes nothing. A get-up
under way is never stopped by a key: the key's move follows it. If a step on
the way is refused or fails (the battery, the model, a get-up that does not
get him up), the eyes flash the refused signal and the log says why.

Keys by what they are:

| Kind | Keys | While a wish is on its way |
|---|---|---|
| Moves: set the wish | B6 stand, A7 rest, A3 B3 C3 A2 B2 C2 A1 tricks, A4 B4 C4 gaits, A6 C6 and B7 B5 from still, B1 get up | the newest replaces it |
| Changes to the walk under way | A4 B4 C4, A6 C6, B7 B5 while walking | applied at once |
| Changes to the walk on its way | A6 C6, B7 B5 pressed after a walk's key, before he walks | he starts with them applied, by the same rules as while walking |
| Not moves: keep their meaning | A5 random mode, C7 exploring mode, C5 calibration posture (twice: the self-measurement) | the newest replaces it |
| Nothing | C1 | recorded |

**Postures.** B6 stands, A7 rests, C5 takes the calibration posture. Each
first stops a walk or a trick. From a side or his back B6 and A7 get him up
first. With his servos off C5 stands him up first. A walk's or a trick's key
in the calibration posture stands him up first. C5 is refused while he is
down (on a side, his back or his nose).

**Walking.** A4, B4 and C4 start walking forward in that gait, or change
gait while walking. Each gait has speed levels 1 to 5 forward and backward
(the trot only 3 backward). B7 and B5 change the level and never reverse
him: the direction changes only through a stop. Not walking, B7 starts
forward and B5 backward at the slowest level in the gait last used. A6 and
C6 turn in place when he is not walking, and steer (up to 3 steps each way)
when he is. B7, B5 and the gait keys put the steer back to neutral. Every
stop resets the level, the heading and the steer.

**Exploring mode.** C7 starts it: he keeps finding out what is around him and where he is in it. He stands, looks
about with his head, level for what stands and down for the floor before his feet, turns on the spot, and walks a short
way to where the floor he knows ends, then looks again. Every so often he pauses for one of the small moves or tricks of
the random mode.

How to tell it from the random mode, beside the yellow eyes. Exploring, he stands nearly all the time, and what moves
is his head, slowly and one look after another: level to one side and the next, then down at the floor and across from
one side to the other. Between two looks nothing else of him moves. About every 25 seconds he pauses for 7: only then
do the small moves of the random mode come (a twitch of the tail, a shift of his weight, a glance), one at a time, and
one that has begun is played to its end before he looks again. In the random mode those small moves and the tricks come
all the time, his head looks about quickly and at random, and he sits and lies down by himself. Exploring, he sits
only when something really came close in front of him, and gets up again for his next look. His head never goes with
his legs: when he stands up or sits down it stays where his look has it, or moves to straight ahead at the pace of his
looks, and when a key ends the mode it goes back to straight ahead at that pace. Sight is in use while it lasts, so the pictures a person could look at are recorded; the map he makes is
kept on the card. C7 again asks for a look around now. Every other key ends the mode and does its own action, a trick
key and A5 too. It is the random mode's behaviour in another setting, and everything that holds for a key's move holds
for his own: the distance guard stops a walk into something and refuses one that would begin into it (he sits, stays
put for a few seconds and goes on), the watch stops a walk that goes wrong, a low battery lays him down until it has
recovered, and after a fall he gets up, does not know where he is, and looks about until he does.

He puts a foot only where something has told him there is floor, as it lies from his own body and not from where his
map has him: where his four feet stand, where his distance sensor, looking down, heard the floor, and the ground
between such places. A mark he sees on the floor counts only on a floor that gives his sensor no echo. He cannot see a drop, and a hole or a notch in a
table's top between two places he heard he would not notice. What he knows of the floor he does not keep for long: at
each place he stops he looks down and turns his head slowly from one side to the other, hears the floor again, and then
walks.

He looks down in three ways, each with his head turned slowly from side to side. One is shallow, and hears the floor a
leg ahead. One is as steep as his head goes, and hears it just ahead of his shoulders, in a narrow strip between his
front feet. One lies between the two, and with his head turned to a side hears the ground beside and ahead of each front
foot. A rug or a rough floor answers all three; a smooth floor throws a shallow sound away and may answer only the
steeper ones, or none. Which looks his floor answers he learns from the readings, and what protects him at an edge
depends on it:

- A floor that answers the shallow look. He walks with his head held down so, turning it from side to side, hears the
  floor as he goes, and a leg goes on for up to 25 cm while the floor keeps answering ahead. Where it stops answering,
  the floor ends for him and the leg ends. This protects him at an edge of a table whose top answers, whichever way
  the edge lies to him.
- A floor that answers the middle look and not the shallow one. He walks a leg only where that look has heard ground
  beside and ahead of both front feet far enough for real steps (strides of 16 mm and more: shorter ones his feet push
  and he does not go); where it has not, he looks again and does not shuffle. This protects him at an edge in the same
  way, whichever way it lies.
- A floor that answers only the steep look: a smooth, hard floor, the owner's wood floor among them. What he hears
  there is a strip of ground under his head, narrower than his feet stand, so hearing holds no walk. He walks all the
  same: at each place he stops he looks steeply down from side to side, and when the floor answered all the way he
  takes the ground 15 cm about his feet as floor on assumption, walks a leg of some 8 cm with his head up, or turns,
  and looks again. Where that look loses the floor's echo under his head, the floor ends there for him and he does not
  go on. That catches an edge straight ahead of him. It does not catch one beside or behind him, or one that runs
  along his way: on a smooth table stay with him. The recording says each time that the ground was assumed.
- A floor that gives no echo at all. See below: nothing protects him there.

On a floor that answers, an echo counts as floor only when it reads what his own floor reads there. What that is was
learned from his recordings (the readings of the run of boot 58, standing with his head down: 10 cm where the old rule
had 7), with the spread those readings had: from 2 mm nearer to 2 cm further. So a wall, a chair or a hand just beyond
an edge is not taken for floor unless it happens to read the same, and neither is ground that lies much lower than his
feet. Where on the floor that echo comes from the recordings do not say: he takes the nearest place it can be.

What does not protect him on any floor: a hole or a notch between two places he heard. And being lifted and set down
elsewhere while kept level is noticed only by what he sees: when it no longer fits his map he lets go of the floor he
knew and looks again, and he lets go of it whenever the mode is started. Tip him clearly when you lift him: that he
always notices. Wherever the floor he knows ahead is short he walks slower, and his steps are shorter.

A floor that gives his sensor no echo at all, however he looks, he walks on anyway, on assumption: after one steep look
from side to side that hears nothing he takes the ground 15 cm about his feet as floor, walks a leg of some 8 cm or
turns, and looks again. On such a floor nothing holds him at an edge: he would walk off a table whose top gives no
echo. The recording says each time that the ground was assumed and not heard.

**A smooth hard floor or table top is the same.** It answers only the steepest look, and that echo is of the ground
under his own head: it says nothing of the ground beside, behind or a step ahead of him. When the two flatter looks
have heard nothing he walks and turns there on assumption too. He stops where the ground under his head ends, and
nothing else holds him at an edge. In made runs a foot went off such a table in about one run of three. Only on a top
that answers his flatter looks does he go by what he hears alone. On a table, keep a hand right at him.

He turns on the spot only where the floor he knows holds all four feet through the turn; a turn may be less than he
wanted. On a floor he knows by hearing alone that is seldom: his sensor cannot hear the ground where his hind feet
swing, so he turns only after a straight walk. With no way ahead and no turn, and only then, he walks a few centimetres
straight back, and only over ground his own feet have already stood on, whatever the floor (nothing looks behind him);
and he looks each way again about once a minute. His head turns slowly while sight is in use (about 40 degrees a second in a dim room), so that the points he
follows are not smeared; a look is over when the head is there. A walk or a turn stops at once when his pictures stop,
when he no longer knows where he is, or when his place is corrected under him. After a fall, a lift by hand and a trick
he does not know where he is and only looks until he does; a sit and a stand of his own do not cost him that. With his
head down, the distance guard sees what stands nearer than the floor's echo would be (about 5 cm with the head
fully down), not further: what reads as the floor does is the floor, and never sits him down. A look of his own that
turns his head onto something near does not sit him down either: it did not come close, he looked at it; the eyes
show blue. Something close that he already has in his map (a wall, a box he has looked at) does not sit him down: a walk
at it is stopped as for anything, and he stays up and goes on; something that comes nearer than his map has it there (a
hand, a face) gets the whole reaction, the look and the sit. His small idle moves come only in his pauses, and never while he looks. In this mode the guard backs him off, and he plays a trick, only
onto floor he knows; else he stays. None of this has run on him yet: stay with him on a table.

| In the exploring mode | does |
|---|---|
| C7 | asks for a look around now; the mode goes on |
| A5 | ends it and starts the random mode |
| B6, A7 | end it; he stands, or lies down |
| A4 B4 C4, A6 C6, B7 B5 | end it and walk or turn |
| rows 2 and 3, A1 | end it and play the trick |
| B1 | ends it; the get-up, refused when he is not lying |
| C5 | ends it; the calibration posture |
| C1 | nothing; the mode goes on |

| C7 pressed | does |
|---|---|
| standing, sitting, lying, limp, in the calibration posture | starts the exploring mode (he stands up by himself for it) |
| while he walks, plays a trick or measures himself | ends that the safe way first, then starts the mode |
| in the random mode | ends it and starts the exploring mode |
| on a side or his back | starts the mode; he gets up by himself for it |
| while a laptop holds him, in maintenance, during a flash or an update | refused, with the refused signal |
| his motion sensor has failed | refused, with the refused signal |

There is no key that freezes him, and no one key stops him at once in every mode. What stops him:

| He | is stopped by |
|---|---|
| walks, turns, plays a trick, is in the random or the exploring mode | B6 (he stands) or A7 (he lies down); any other key ends the exploring mode too |
| is held by a laptop | A7: he stops where he is and is moved nowhere (every other key is refused then) |
| is on his way down in maintenance | A7: he stops where he is, servos on, until A7 or `kilo maintenance on` again |
| moves from one posture to another | no key: B6 and A7 take him on to standing or to lying |
| gets up after a fall | no key |

Nothing holds him still against the guard, his own get-up and his idle moves but maintenance. C7, which used to be
the stop, now starts the mode that walks: B6 is the stop.

**When his motion sensor has failed.** The board says so. Nothing can then
tell him whether he does what the model says, and the board neither balances
nor feels a fall. Whatever he is doing, on his feet or sitting, his eyes give
the refused signal and he lies down as A7 lays him down, 2 to 4.5 seconds in
all (`[loops.readers]` `sensor_down_s`); a trick, a walk, the random mode or the exploring mode under way is first stopped the way a
key stops it. A get-up under way gives up and he is limp, and so he is, with
the "gave up" signal, if there is no way down from the pose he is in. Lying,
he stays as he is. While a laptop holds him he stands until it lets go. The
calibration pose (C5) he keeps, for a hand may be on his legs: A7 lays him
down from it.
Until the sensor works again only A7 (and maintenance) does what it
says, and limp not even that: the other move keys are refused.
To get him back, make him limp, for only then does his board start the sensor again:
press A7 and leave him alone for 3 seconds. Without a key he goes limp by himself after
2 minutes, and `kilo maintenance on` does it too. Limp, his board starts the
sensor at once (how long that takes on him nobody has timed), and then believes what it says after 10 seconds
at the latest (`[board_imu]` `settled_most_ticks`). Then press B6: he stands up if the sensor works again. If
his eyes give the refused signal, it does not yet; the board goes on trying every 5 seconds while he is limp. If he still will not
stand after a minute, switch him off and on with him lying still.

**The laptop.** What the laptop asks he keeps doing when it lets go of him or the
connection drops: he stays as he is, as after a key. While a laptop holds him every key is
refused but A7, which stops him where he is and moves him nowhere.

**Maintenance.** For charging him or working on him, from the laptop:
`kilo maintenance on --host IP` (`off`, `status`). He lies down, goes limp
and then nothing moves him. Every key is refused but A7, which rests him and
makes him limp again; pressed while he is still on his way down it stops
him where he is with his servos on: A7 again, or `kilo maintenance on` again, lays him
down. `status` says whether he is limp, and if not, why. No pictures are
recorded, and the battery tools leave the time out. After `off` he lies as
he is, on his side too, until a key or the laptop asks something of him. A restart ends it: `kilo reboot` says so, and `kilo update` switches it on again once he is
back.

**Random mode.** A5 starts the behaviour. A5 again asks for one of its
tricks. A trick key plays its trick and the random mode goes on after. Any
other key ends it and does its own action. A trick asked for with A5 that
cannot play is refused as a trick key's is (below): the orange flashes when
the battery is too low for it, the purple ones when it cannot be made or he
does not sit or stand for it within 10 s. A trick the random
mode picks by itself is skipped without a signal when it cannot play, and
another is drawn later; its small moves go on. It picks from every trick he has
that begins in the posture he is in, also those he is expected to fall in: those on
no key and those he has played least come most often. When something rushes at him
he always startles: he drops what he was doing by himself, stands braced and
looks at it for two seconds; sitting because something came too close, he
leans back instead. He cannot tell while he turns, or moves his head or his
body, himself. Not while a trick you asked for plays, nor when
he rests for a low battery.

**Tricks.** Rows 2 and 3 play the original Nybble's tricks, each made from
the model when asked. The same key again while it plays changes nothing.
Another trick key replaces it. B6, A7 and a walk key stop a trick. No
trick is refused because he may fall in it, or fell the last time: he tries, and the
recording says how it went against what was expected. It is refused when the battery is
too low for it (what its earlier plays on this pack took from the pack, and
never below 6.6 V at rest, where the pack is empty), when his motion sensor has
failed, or when it cannot be made. Tricks that are on no key play in the random
mode, and from the laptop: `kilo trick NAME --host IP`; the laptop's trick
sets the wish as a key does. C2, come here, begins standing: sitting or lying he
stands up first.

**A1, rear up.** The mind makes the rear-up from the body model: he
crouches, puts the tail tip on the floor behind him, rears up onto his hind
feet with the tail as a prop, bats with each front paw, and comes down the
same way to standing; any key that moves him brings him down. Sitting or
resting, he stands up first. He stands
on the hind feet up to about 70 degrees nose up, where the hind servos carry
the least: he stands leaned to one side there, and the hind leg on that side
carries the more. The stand leaves the hind legs room for the board to take
that lean back. If no stand keeps the hind servos under what they hold with
that room, he tries the one that comes nearest to it.

**B1, get up.** Lying on a side or his back, he rights himself once he lies
still. After a fall the mind also does this by itself once he has lain still for 2 s,
once per spell on the floor. A fall is what happens to him while his servos hold him.
Turned over by hand while he is limp (after A7, or once he has gone to sleep) or
in the calibration pose he has not fallen, and stays as he is laid; so he does in
maintenance, and before a key or the laptop has moved him since he was switched
on. Once he has been up again, also after maintenance, a fall counts as before. A5
lets him get up by himself wherever he lies. A key always asks again. Refused when he is not
lying there.

**C5 twice.** C5 pressed twice with no key between runs the
self-measurement. Any key stops it.

## Eye signals

The eyes are the six lights of the distance sensor on his head. A signal
exists only for something the person beside him can act on. Everything else
goes to the log.

What the eyes show, highest priority first:

| Eyes | Meaning |
|---|---|
| steady white | The board is being reprogrammed from the SD card. Do not switch him off. |
| steady blue | Something is too close in front. |
| steady red | Something is very close in front. |
| steady dim cyan | Maintenance: he is limp and will not move. |
| slow dim cyan blink | Maintenance, but his servos are still on. If it goes on, press A7 to lay him down. |
| three quick green flashes | A job finished well (measured, got up). |
| three quick purple flashes | Refused: the key or request did not start. Without a key pressed, some 10 s after his board started: his sense of which way is up was never confirmed, and he goes by it as it is. He takes keys, but gets up by himself only when asked; if he stands or moves oddly, lay him down and start him again, held still. Or at any time: his motion sensor failed (above); then every move key but A7 gives it too. |
| three quick orange flashes | Refused because the battery is too low for it. |
| three quick red flashes | Failed, or the get-up gave up and left him limp. |
| dark after power-on | Not ready yet: also while he finds out which way is up, a few seconds if he is left still, 10 at most. If they stay dark, his motion sensor may have failed (one purple signal, and each move key refused), or the board may be running a program his mind may not drive: `kilo status` says so, and what to do. |
| dark with a dim green blink every 5 s | Light sleep. |
| slow white blink | Busy with a job he must not be disturbed in (the self-measurement, the get-up). |
| steady green | Ready, nothing in front. |
| steady yellow | The exploring mode is on (C7), nothing in front and the battery not low: where the eyes would be green. Every other signal shows over it as it does over green. |
| steady orange | Ready, nothing in front, and the battery is low: just above where the keys' moves would be refused for it. The random mode and the exploring mode rest then too. |

Blue and red show in every state once he is ready, but not in maintenance;
there a flash shows over the dim cyan. Otherwise a flash waits up to 3 s
for the guard's colour to clear and is dropped after that.

Each signal also names a sound (`signal_sound()`), but no speaker is wired.
Do not add a signal or a sound without the owner asking for it.

## When the battery gives out

He plays down to what the hardware can take, so these can happen; each is
also in the log with the voltage and what he was doing. If the board's
battery guard trips, he goes limp where he is and stays limp until he is
switched off and on; if the board restarts, he freezes or drops limp for a
moment. If he tips over while his board lays him down for a low battery or a lost link,
the mind knows at once that he is down, and leaves him to the board. If the Pi's supply sags, the red light on the Pi goes out; if the
Pi stops altogether, he halts mid-move, lies down within about two seconds
and goes limp; if the pack cuts out, every light goes dark at once. A servo
giving way shows as one leg folding while the others hold.
