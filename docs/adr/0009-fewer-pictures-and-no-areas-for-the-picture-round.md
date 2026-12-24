# ADR 0009: Save only pictures that are needed; no areas for the picture round

Status: accepted (2026-12-24). Adds to [ADR 0005](0005-picture-cameras-and-picture-round.md). Tried offline (PLANNED): section 5bu of
[TEST_RESULTS.md](../TEST_RESULTS.md); the run in Gazebo follows as section 5bw (5bv: the start that failed).

## Context
The two full runs in the factory gave 4400 and 3414 pictures. The owner wants fewer pictures and less floor driven twice, and proposed to give every robot its own area
(sector division). Measured on the two runs: 53 and 70 % of the floor that was crossed after the exploration was nearly over was crossed by two or more robots.

## Options and what the tests showed
| Option | Result |
|---|---|
| **Save a picture only when it shows a surface that still needs one** | the two runs replayed: 31 and 36 % of the pictures keep 96 and 98 % of the finished surfaces |
| Save every third picture | the 3D hall from the network is as good as with the rule (88 % right, 88 % found from 1138 pictures; the rule: 87 and 90 % from 1240). But it does not know which surface still needs a picture, so the picture round has nothing to go by |
| Areas only for the picture round | factory: 803 to 893 m of way instead of 865 m, no clear gain |
| Areas from the start | factory: robots got stuck, only half of the surfaces finished |
| Take missing pictures nearby before driving on | six small halls: 9 % less way. Warehouse, 3 start formations: 569 m instead of 535 m and 570 s instead of 449 s |

A camera robot photographs most surfaces while it explores. What is left lies scattered over the hall, so areas do not shorten the way: every robot still has to go everywhere in its
area. The way is long because the robots cannot turn on the spot and the camera looks only forward.

## Decision
- `picture_rule:=needed` is the standard. `all` gives the old behaviour.
- The merged map and the pictures of the whole team decide. A robot that gets no map for 30 s saves everything again: too many pictures are better than missing ones.
- No areas for the picture round.
- "Nearby first" stays in the code but is off (`view_near_m:=0`).
- The mission ends when, for 30 s, nobody drives to a place and nobody can reach one that is left.
- A robot that already stands at a place but looks elsewhere drives 1.6 to 3 m away and comes back straight.

## Consequences
- Fewer pictures mean less for the 3D model to average over. Whole hall from `n7_pictures_real2`, offline: network 82 % right and 93 % found with 3414 pictures, 87 and 90 % with 1240.
- The rule needs the map of the team. On a robot that has lost the connection it does nothing, and the disk fills as before.
- **The way driven twice is not solved.** It is the same as before, within the scatter of single missions.
