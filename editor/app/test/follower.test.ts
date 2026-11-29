// robot.json's "follower" section: the path follower's settings, which the robot reads at boot (Java's
// FollowerConfig.fromRobotFile) and the Sim preview follows with. The editor reads it, edits it on the
// Follower settings tab, and writes back only the settings that are set.

import { describe, expect, it } from "vitest";
import { makePathSpec, makeWaypoint } from "../../core/src/index.ts";
import { parseRobot, writeRobot } from "../src/io/robotField.ts";
import { DEFAULT_ROBOT_SETTINGS } from "../src/model/project.ts";
import { simulate } from "../src/sim/preview.ts";
import { DEFAULT_DRIVE } from "../../core/src/index.ts";

describe("robot.json's follower section", () => {
  it("is read by FollowerConfig's names and written back as it was", () => {
    const robot = parseRobot('{ "massKg": 60, "follower": { "easeInPerSecond": 8, "settleSeconds": 0.2 }, "teamNote": "kept" }');
    expect(robot.follower).toEqual({ easeInPerSecond: 8, settleSeconds: 0.2 });
    const out = JSON.parse(writeRobot(robot));
    expect(out.follower).toEqual({ easeInPerSecond: 8, settleSeconds: 0.2 });
    expect(out.teamNote).toBe("kept");
  });

  it("is left out of the file when nothing is set", () => {
    expect(DEFAULT_ROBOT_SETTINGS.follower).toEqual({});
    expect("follower" in JSON.parse(writeRobot(DEFAULT_ROBOT_SETTINGS))).toBe(false);
    const cleared = { ...parseRobot('{ "follower": { "easeInPerSecond": 8 } }'), follower: {} };
    expect("follower" in JSON.parse(writeRobot(cleared))).toBe(false);
  });

  it("refuses a setting the robot would refuse", () => {
    expect(() => parseRobot('{ "follower": { "easeIn": 8 } }')).toThrow(/easeIn/);
  });

  it("is what the Sim preview follows with", () => {
    const spec = makePathSpec({
      waypoints: [makeWaypoint(0, 0, 0), makeWaypoint(3, 0, 0)],
    });
    const robot = DEFAULT_ROBOT_SETTINGS.config;
    const run = (follower: Record<string, number>) => simulate({ spec, robot, drive: DEFAULT_DRIVE, shove: null, follower });
    const standard = run({});
    const patient = run({ settleSeconds: 0.5 }); // must hold still for 0.5 s, not 0.1 s, before it is finished
    expect(standard.ok && patient.ok).toBe(true);
    if (standard.ok && patient.ok) {
      expect(patient.finishSeconds - standard.finishSeconds).toBeCloseTo(0.4, 1);
    }
  });
});
