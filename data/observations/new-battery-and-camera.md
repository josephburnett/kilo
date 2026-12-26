# The new battery and the camera

Reported by the owner on 2026-12-26, with Kilo on the bench. Nothing here is a sensor reading.

- A new battery is fitted: Admiral 3500 mAh 2S 7.4 V Li-ion (two NCR 18650 cells in series), XT30 power
  lead, 2S XH balance plug, SKU ADM6024-011. The seller lists 106 g, 71 mm long, 19 mm wide, 3C discharge
  (about 10.5 A), 0.5C charge (about 1.75 A). Not weighed here.
- Its charger is a SkyRC e3 (SK-100081-08): it charges through the balance plug at about 1 to 1.2 A to
  4.2 V a cell.
- A camera is fitted in the Pi's camera socket: Arducam 5 MP OV5647 Camera Module V1 (B0033). Its weight
  and where it sits are not recorded yet.
- The owner: data from now on is from the new build (new weight and balance, new battery). The first boot
  seen on the new battery is the one that ran build 1adb2985 on 2026-12-26 (the mind reported 37 earlier
  boots on the card; the repository held 32 at the time).
- The owner will leave Kilo powered while the charger is connected so the camera can be tested. The pack
  voltage read in those boots is the charger's as much as the pack's: such boots must not teach the
  battery table, the resting curve or the tired mark. Which boots these are has to be recorded here as
  they happen.
- The owner, the same day: the battery is attached further back than the old one, so that "his center of
  gravity is about only 2mm from the centerline between his front and back hips". Which side of that
  line (toward the head or the tail), and how he found it, are not recorded. The model's centre of mass
  is not changed on this report: it waits for a weighing and the self-measurement.
- The owner, the same day: the 2 mm is toward his head; before the new battery he thinks it was about
  3 mm toward the head. He asks that this be confirmed with measurements. (The model, for the old build:
  the masses put the centre of mass 4.4 mm ahead of the hips' midpoint standing, and the fitted
  correction takes 3.0 mm off that: 1.4 mm toward the head.)
- On the charger (the owner's report, and the readings near 8.3 to 8.5 V): boots 39, 40 and 41, and
  boot 42 until the owner took the charger off during it. None of them is battery evidence. A boot after
  42 hung at its start (a diagnostic build of the main session's, never committed) and recorded nothing.
- The camera: in boots 40 to 42 nothing answered at the sensor's I2C address, before and after the owner
  reseated the ribbon (he reports the right socket and the right way round).
- The camera's fault was the small connector between the lens unit and its board: the owner pressed it
  out and back in, and the sensor answered (first under Linux on the same Pi and ribbon, which had failed
  three boots running, then in boot 43 under Kilo's own kernel: chip id 0x5647, the first frame 0.92 s
  after power-on, none dropped). The ribbon measured sound: 3.3 V on its supply and both I2C lines at the
  camera end.
- Boot 43, the first picture (kept outside the repository): the camera looks forward and is the right
  way up; a desk, a chair and a wall socket are recognisable, in plausible colours, soft in focus up
  close. Over the cable a stream ran at 1.7 pictures a second (660 kB/s) while the sensor made 15.
- The owner, on the first picture: the camera is fixed firmly to Kilo's head, its lens through the gap at
  his right ear, so it turns with the head (pan and tilt move the view) and its angle to the head does
  not change. The dark soft shape in the picture's lower left corner is part of his face in the field of
  view; it is always there.
