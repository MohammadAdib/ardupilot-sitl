"""Tries out the program as it is installed:   <the program> --check result.txt

CI runs this on each installer's result, where the parts that a source checkout doesn't have can fail: bundled
libraries, certificates, the SITL builds, folders to write to. It starts the GUI and a plane, waits for it on the
map, streams its camera to a player, stops the plane, and writes what worked to the file. Exit code 0 if all did.
With SITL_CHECK_CAMERA=optional a computer without OpenGL 3.3 passes too.
"""

import faulthandler
import os
import sys
import threading
import time
import traceback
import tkinter as tk

import sitl_gui as g

INSTANCE, CAMERA_PORT = 50, 18570          # out of the way of anything that may be running


def run(path):
    lines, failed = [], []
    crash = open(path + '.crash', 'w')              # where every thread was, if it crashes or hangs
    faulthandler.enable(crash)
    faulthandler.dump_traceback_later(330, file=crash)

    def note(good, what, detail=''):
        lines.append('%-4s %s%s' % ('ok' if good else 'FAIL', what, '   [%s]' % (detail,) if detail != '' else ''))
        if not good:
            failed.append(what)
        with open(path, 'w', encoding='utf-8') as f:            # as it goes: something may hang
            f.write('\n'.join(lines) + '\n')

    note(True, 'started', '%s, Python %s, Tk %s, program in %s, data in %s' % (
        sys.platform, sys.version.split()[0], tk.TkVersion, g.ROOT, g.DATA))
    try:
        steps(note)
    except Exception:
        note(False, 'no exception', traceback.format_exc())
    note(not failed, 'all of it')
    return 1 if failed else 0


def steps(note):
    g.CAMERA_HOST = '127.0.0.1'
    root = tk.Tk()
    app = g.App(root)

    def wait(test, seconds):
        end = time.time() + seconds
        while time.time() < end and not test():
            root.update()
            time.sleep(0.01)
        return bool(test())

    # the window, and a map in it: HTTPS, certificates, JPEG decoding
    tiles = app.map.tiles
    note(wait(lambda: tiles.visible and all(k in tiles.mem for k in tiles.visible), 40), 'the map loads',
         '%d of %d tiles, %s' % (sum(k in tiles.mem for k in tiles.visible), len(tiles.visible),
                                 'Pillow' if g.Image else 'no Pillow'))
    # a plane, through the launcher
    app.v_inst.set(str(INSTANCE))
    app.v_udp.set('off')
    before = {pid for pid, _ in g.all_sitl_processes()}
    app.start()
    up = wait(lambda: INSTANCE in app.last and app.last[INSTANCE].lat is not None, 90)
    note(up, 'a plane starts and shows on the map',
         app.last[INSTANCE] and 'mode %s' % app.last[INSTANCE].mode if up else app.out.get('1.0', 'end').strip()[-1500:])
    if up:
        everyone = g.all_sitl_processes()
        note(any(pid in g.sitl_pids([INSTANCE])[INSTANCE] for pid, _ in everyone), 'its process is found', everyone)
        camera(app, note, wait)
        # it restarts, as a ground station may ask of it: on Windows it is another process then
        link = app.fleet.links.get(INSTANCE)
        for _ in range(2):
            if link is not None:
                link.command(g.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
                wait(lambda: app.fleet.links.get(INSTANCE) not in (None, link) and INSTANCE in app.last, 40)
                was, link = link, app.fleet.links.get(INSTANCE)
                note(link not in (None, was) and INSTANCE in app.last, 'it comes back after a restart')
        note(g.stop_sitl([INSTANCE])[INSTANCE], 'Stop vehicle ends it')
        note(wait(lambda: INSTANCE not in app.last, 20), 'it leaves the map')
        note(wait(lambda: not {p[0] for p in g.all_sitl_processes()} - before, 10), 'and no process of it is left',
             g.all_sitl_processes())
    app.on_close()


def camera(app, note, wait):
    app.v_cam_port.set(str(CAMERA_PORT))
    app.v_cam_mode.set(g.CAMERA_MODES[0])          # the smallest picture: these machines draw it without a graphics card
    app.on_camera_mode()
    app.toggle_camera()
    feed = app.feed
    if feed is None:
        note(False, 'the camera starts', app.last_msg[0])
        return
    live = wait(lambda: feed.error or not feed.is_alive() or (feed.status.get('live') and app.cam_photo), 90)
    if feed.error or not live:
        optional = os.environ.get('SITL_CHECK_CAMERA') == 'optional'
        note(optional, 'the camera streams' + (' (skipped)' if optional else ''), feed.error or feed.status)
        return
    pictures, trouble = [], []
    want = 3 if feed.status['light'] else 30           # with no graphics card a picture can take seconds

    def play():
        import av
        try:
            with av.open('rtsp://127.0.0.1:%d/video' % CAMERA_PORT, options={'rtsp_transport': 'tcp'}, timeout=30) as c:
                for frame in c.decode(video=0):
                    pictures.append((frame.width, frame.height))
                    if len(pictures) >= want:
                        return
        except Exception as e:
            trouble.append(repr(e))
    player = threading.Thread(target=play, daemon=True)
    player.start()
    wait(lambda: not player.is_alive(), 90)
    note(len(pictures) >= want, 'the camera streams', '%s%d pictures of %s, drawn by %s, %.1f FPS' % (
        '%s; ' % trouble[0] if trouble else '', len(pictures), pictures[0] if pictures else '?', feed.status.get('renderer'),
        feed.status.get('fps', 0)))
    app.stop_camera()
