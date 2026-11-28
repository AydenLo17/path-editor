---
title: Path events
description: When the follower fires each event, and what happens to events at a finish or a cancel.
sidebar:
  order: 11
---

An **event** is a name at a place on a path. The follower runs once per loop, so it has to choose which loop
fires each event, and what to do with events at a finish or a cancel.

## What it does

1. Events come from the `events` list in [the path file](/files/path-file/), or from code with `addEvent` and
   `addEventAtWaypoint`.
2. Events are kept sorted by position. Two at the same position fire in the order they were added, file events
   first.
3. Each loop the follower works out how far the robot progressed since the last loop.
4. It fires every event that is less than half of that ahead. That is the loop nearest to passing the event.
5. When an event fires, its own action runs first, then every listener in the order they were added.
6. An event the robot has already passed, for example after a shove, fires on the next step. Events are never
   skipped during a run.

[`FollowPathCommand`](/reference/wpilib/followpathcommand/) adds a listener that starts the command bound to each
name.

| Case | What happens |
| --- | --- |
| An event at position 0 | Fires on the first step |
| Progress goes backward | Zero lead. An event never fires early. |
| A turn on the spot | Progress comes from the heading, so events fire as the turn reaches them |
| The end of a path that stops | Every event fires as soon as the robot is inside the finish band. It does not have to be slow or settled. |
| A normal finish, stopping or rolling | Any event that has not fired fires then |
| `cancel()` | Unfired events are dropped. `step()` returns zero velocity. |
| `start()` again | The record of what fired is cleared, and every event fires again |
| A [moving goal](/concepts/moving-goals/) re-plans | Events ahead keep their share of the distance left |

:::caution
A canceled path does not fire the rest of its events, and `FollowPathCommand` calls `cancel()` when it is
interrupted. If an event must be undone, such as raising an intake again, do it in the code that cancels the
path.
:::

:::caution
Add events in robot init, before the first `start()`. Adding one while a path is running clears the record of
what has fired.
:::

## The numbers

| Name | Value | Unit | What it is |
| --- | --- | --- | --- |
| Timing error | at most half a loop of travel | | 4 cm at 4 m/s on a 50 Hz loop, where the robot moves 8 cm between loops |
| Progress rate cap | 8 | m/s | A jump in progress is not treated as speed |
| `positionToleranceMeters` | 2 | cm | Finish band, position |
| `headingToleranceRadians` | 1 | ° | Finish band, heading |

## What it does not do

- **Events do not wait.** Nothing stops the robot until a mechanism is ready.
- **They are not timed.** An event is at a place, not at a number of seconds.
- **The follower does not check that anything is listening.**
  [`PathLibrary`](/reference/wpilib/pathlibrary/) has `requireAllEventsBound()` to catch that at boot.

## More

- [Events](/guides/events/): bind events to commands.
- [`PathFollower`](/reference/follow/pathfollower/) and [`PathEvent`](/reference/core/pathevent/)
- [The follower](/concepts/the-follower/): the rest of the step.
