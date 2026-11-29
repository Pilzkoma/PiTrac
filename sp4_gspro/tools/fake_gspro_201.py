#!/usr/bin/env python3
"""A stand-in simulator for the shot-mode check (docs/superpowers/plans/2026-11-29-shot-mode.md).

Listens on a GSPro port; to the first launch monitor that connects it sends
Code 201 with a sand wedge at 31.5 yd, after --gap seconds a putter, after
another --gap seconds it closes. After each step it prints the shot-mode
state file pitrac_lm should have written, so the run reads like:

    after 201 SW 31.5 yd:  mode short   connected True
    after 201 PT:          mode putt    connected True
    after close:           mode full    connected False

    python3 sp4_gspro/tools/fake_gspro_201.py [--port 921] [--gap 2]
"""
import argparse
import json
import socket
import time

STATE = "/tmp/jetson_lm_shot_mode.json"
SW = {"Code": 201, "Message": "GSPro Player Information",
      "Player": {"Handed": "RH", "Club": "SW", "DistanceToTarget": 31.5}}
PT = {"Code": 201, "Message": "GSPro Player Information",
      "Player": {"Handed": "RH", "Club": "PT"}}


def state():
    try:
        with open(STATE) as fh:
            d = json.load(fh)
        return "mode %-6s connected %s" % (d.get("mode"), d.get("connected"))
    except (OSError, ValueError) as e:
        return "no state file (%s)" % type(e).__name__


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=921)
    ap.add_argument("--gap", type=float, default=2.0)
    args = ap.parse_args()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.port))
    srv.listen(1)
    print("listening on %d" % args.port, flush=True)
    conn, addr = srv.accept()
    print("launch monitor connected from %s" % (addr,), flush=True)
    for label, msg in (("201 SW 31.5 yd", SW), ("201 PT", PT)):
        conn.sendall(json.dumps(msg).encode("utf-8"))
        time.sleep(args.gap)
        print("after %-16s %s" % (label + ":", state()), flush=True)
    conn.close()
    time.sleep(args.gap)
    print("after %-16s %s" % ("close:", state()), flush=True)
    srv.close()


if __name__ == "__main__":
    main()
