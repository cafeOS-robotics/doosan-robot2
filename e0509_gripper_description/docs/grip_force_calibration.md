# RH-P12-RN(A) grip force vs Goal Current

Measured 2026-12-26 on the E0509 setup (stock tips, flange X1, operating mode 5 =
current-based position, profile acceleration 3447).

## Method

- A 1 kg kitchen scale was squeezed between the fingers. A rigid spacer on the
  scale platform made sure only the pad centre pressed the platform; an earlier
  run where the scale top touched another part of the gripper was discarded.
- Finger gap at contact about 72-73 mm (pulses 278-288).
- Each step: GripperCommand toward 50 mm with `max_effort` = Goal Current, so the
  fingers stop on the scale and push with at most that current. The current was only
  raised, never lowered, and the reading was taken after it settled (about 10 s).
- The scale reading is the squeeze force of one finger (the two fingers push against
  each other; do not double it).

## Result (gap about 72 mm)

| Goal current [mA] | Present current [mA] | Position [pulse] | Scale [g] | Force [N] |
|---|---|---|---|---|
| 20 | 19 | 276 | 0 (fingers did not move) | 0 |
| 25 | 24 | 278 | slipping | - |
| 30 | 29 | 279 | slipping | - |
| 35 | 35 | 280-281 | 287 | 2.8 |
| 40 | 39 | 281-282 | 307 -> 340 (jump) | 3.3 |
| 45 | 44 | 282 | 363 | 3.6 |
| 50 | 49 | 284 | 455 | 4.5 |
| 55 | 54 | 284 | 464 | 4.6 |
| 60 | 60 | 285 | 514 | 5.0 |
| 65 | 64 | 285 | 623 | 6.1 |
| 70 | 69 | 286 | 635 | 6.2 |
| 75 | 74 | 285-286 | 647 -> 713 | 7.0 |
| 80 | 79 | 286 | 734 | 7.2 |
| 85 | 84 | 286 | 826 | 8.1 |
| 90 | 89 | 287 | 876 | 8.6 |
| 95 | 94 | 287 | 906 | 8.9 |
| 100 | 99 | 287 | 903 -> 899 | 8.8 |
| 105 | 104 | 288 | over 1 kg (scale limit) | > 9.8 |

Linear fit, 35-95 mA:

    F [N] ~= 0.105 * (I_goal [mA] - 9)        (10.7 g per mA, rms 19 g, max 28 g)

Examples: 3 N -> 38 mA, 5 N -> 57 mA, 8 N -> 86 mA. Plot: `python3 tools/plot_grip_force.py out.png`.

## Notes

- The fingers need 20-25 mA to start moving (internal static friction). About 35 mA
  is the smallest current that held the scale without slipping.
- The force rises in steps: when the fingers do not move at a step (55, 70, 100 mA)
  the reading barely changes and catches up at a later step. Expect about +-50 g
  (+-0.5 N) around the fit. Readings also crept by a few to 20 g over 10 s.
- After the fingers stop, the gearbox friction holds the squeeze: the present
  current can drop to about 0 while the force stays. The present current at rest
  therefore does not tell the held force; the Goal Current used to close does.
- Position stepping (Goal Current 150 mA) against the same scale gave about
  +70 g per pulse (0.15 mm of gap) from 260 g at contact: the force then depends on
  the object stiffness, not on the current.
- Only measured near a 72 mm gap. The finger linkage may change the force per mA at
  other gaps; check at the cup diameter before relying on it.
- Do not extrapolate far: the fit gives about 68 N at 661 mA, 7x outside the
  measured range.
