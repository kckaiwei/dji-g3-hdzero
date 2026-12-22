// SPDX-License-Identifier: AGPL-3.0-or-later
// Run the picker with Tinkerglass's host UI and a temporary Analog data directory.
import assert from "node:assert/strict";
import { execFileSync, spawn } from "node:child_process";
import { once } from "node:events";
import { existsSync, mkdirSync, readFileSync, unlinkSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { setTimeout as delay } from "node:timers/promises";
import { tmpDir } from "../../../host/leftovers.ts";
import { linuxC } from "../../../host/testing.ts";

const { before, test } = linuxC;
const mod = resolve(import.meta.dirname, "..");
const root = resolve(mod, "../..");
const ui = join(root, "device/lib/ui");
const common = join(root, "device/runtime/common");
const { paths, files } = JSON.parse(readFileSync(join(root, "contract/device.json"), "utf8"));
const bin = join(tmpDir("ofdm-bin-"), "channels");

before(() => {
  execFileSync("cc", [
    "-DTG_HOST", "-O1", "-std=gnu11", "-I", join(root, "device/sdk"), "-I", join(mod, "gen"),
    "-I", common, "-I", ui, "-o", bin, join(mod, "channels.c"), join(ui, "ui.c"),
    join(ui, "draw.c"), join(common, "tgc.c"), "-lm", "-pthread",
  ], { stdio: "inherit" });
});

function setup(keys: string) {
  const dir = tmpDir("ofdm-switch-");
  const analog = join(dir, paths.analog_dir);
  const radio = join(analog, "radio");
  const log = join(dir, paths.log, files.log);
  for (const p of [analog, dirname(log), dirname(join(dir, paths.run, files.popup))]) mkdirSync(p, { recursive: true });
  writeFileSync(radio, readFileSync("/proc/sys/kernel/random/boot_id"));
  const env = { ...process.env, TG_ROOT: dir, TG_UI_KEYS: keys, TG_UI_FONTS: join(ui, "font") };
  return { env, radio, leave: join(analog, "analog-leave"), log: () => existsSync(log) ? readFileSync(log, "utf8") : "" };
}

test("BACK and power-on leave Analog alone", () => {
  const { env, leave, log } = setup("BACK");
  execFileSync(bin, [], { env });
  assert.match(log(), /open_ofdm_switch/);
  execFileSync(bin, ["--last"], { env: { ...env, TG_UI_KEYS: "OK,BACK" } });
  assert.equal(existsSync(leave), false);
  assert.doesNotMatch(log(), /open_ofdm_channels/);
});

test("a previous boot's ownership marker does not block the picker", () => {
  const { env, radio, leave, log } = setup("EXIT");
  const boot = readFileSync(radio, "utf8");
  writeFileSync(radio, (boot[0] === "0" ? "1" : "0") + boot.slice(1));
  execFileSync(bin, [], { env });
  assert.match(log(), /open_ofdm_channels/);
  assert.doesNotMatch(log(), /open_ofdm_switch/);
  assert.equal(existsSync(leave), false);
});

test("BACK while Analog is stopping exits without opening a channel", () => {
  const { env, leave, log } = setup("OK,BACK");
  execFileSync(bin, [], { env });
  assert.equal(readFileSync(leave, "utf8"), "1\n");
  assert.doesNotMatch(log(), /open_ofdm_channels/);
});

test("OK requests a clean Analog exit and waits for radio restoration before the picker", async () => {
  const { env, radio, leave, log } = setup("-");
  const child = spawn(bin, [], { env, timeout: 10000 });
  const closed = once(child, "close");
  try {
    child.stdin.write("OK\n");
    for (let i = 0; i < 200 && !existsSync(leave); i++) await delay(10);
    assert.equal(readFileSync(leave, "utf8"), "1\n");
    unlinkSync(leave);
    await delay(200);
    assert.doesNotMatch(log(), /open_ofdm_channels/);
    unlinkSync(radio);
    for (let i = 0; i < 200 && !log().includes("open_ofdm_channels"); i++) await delay(10);
    assert.match(log(), /open_ofdm_channels/);
  } finally {
    child.stdin.end();
    await closed;
  }
  assert.equal(child.exitCode, 0);
});

test("a failed leave request keeps the channel picker closed", () => {
  const { env, leave, log } = setup("OK,BACK");
  mkdirSync(leave);
  execFileSync(bin, [], { env });
  assert.match(log(), /Could not ask Analog to stop/);
  assert.doesNotMatch(log(), /open_ofdm_channels/);
});
