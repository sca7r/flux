# The browser demo: how it is designed, and why

This note says who the page is for, what they should understand, and which choices follow from that.

## What the demo is for

Flux is a welding robot that you don't have to program. The page shows a whole job, from a part lying somewhere on the
table to the last weld, and makes clear that nobody taught the robot where to go.

| Visitor | Has | Wants |
|---|---|---|
| Someone who follows a link | 30 seconds | to see what it does |
| A workshop owner | 3 minutes | does it find the part, does it measure, what do I have to do myself? |
| An engineer or recruiter | 5 minutes | how the steps work together, and which program does what |

## What was wrong with the first page

| Finding | Change |
|---|---|
| The robot stood in a white space, so the arc, the thing one looks for, could not be seen | a dim workshop with one lamp above the table |
| A job takes four to six minutes, and most of it is moving | "Auto" plays moves faster than measuring and welding |
| The time slider did not show where the welding was | the strip is coloured by step: find, measure, plan, weld |
| The camera stood still, and the weld was a few pixels wide | the camera follows the torch, from a side where it can be seen |
| Four long run names, three speeds and two open windows | robot and part are two small choices; the windows start closed |
| Words such as "motion_planner" had no explanation | each program has one plain sentence |

## Decisions

- **The camera picks its side.** For each weld and scan it tries 24 directions and takes the one where neither the robot nor a
  post is in the way (`sides` in `run.mjs`). Drag, and the camera is yours; press the button to give it back.
- **Colour means one thing.** Red is the laser, blue-white the arc, orange hot metal. The strip uses the same colours.
- **The weld cools down.** A bead starts white, turns orange and dark red, and is steel after 16 seconds. This is drawn, not simulated, and the text behind the **i** says so.
- **No flicker.** A real arc flickers fast. That can harm people with photosensitive epilepsy, so the light here changes slowly, and the camera's flash comes at most once in 0.7 seconds.
- **The operator's screen** shows the list of joints and one thing below it: the outline that the laser sees, or the speed of the weld.
- **Phones:** all controls are in one panel at the bottom. A window opens at the top.
- **"Reduce motion"** in the system's settings switches off the sparks.

## Checking it

`npm test` in `web/` checks that the browser puts the torch where the simulation had it, and that the camera sees the torch in
at least 80% of the welding time. `node test_web.mjs overhead` checks one job only.
