# Network: internet on the Pi, streaming to VLC/ffplay

`PI` below is the Pi's address on its own Wi-Fi network: `10.42.0.1` with the NetworkManager hotspot,
`192.168.50.1` with `pi/setup-ap.sh`. When in doubt, it is the gateway of the Wi-Fi interface (`ip route`).
Replace `user` with the login on the Pi.

```
PI=10.42.0.1
```

## Internet on the Pi (for git and apt)

The laptop needs its own internet connection on another interface (Ethernet, or USB tethering from a phone).
One Wi-Fi card cannot be on the Pi's network and another Wi-Fi at the same time. Without a second connection, use
option B.

### Option A: through the laptop over SSH (recommended)

Nothing changes on the Pi's network.

1. Laptop: set the Pi's clock. The Zero 2W has no battery-backed clock, and a wrong date breaks HTTPS and apt.
   `-t` gives sudo a terminal for the password; the clock ends up a few seconds behind (the time it takes to type
   it), which does not matter:
   ```
   ssh -t user@$PI "sudo date -s @$(date +%s)"
   ```
   To the second instead, on the Pi inside the session of step 2 (plain `http://`: HTTPS fails while the clock is
   wrong):
   ```
   sudo date -s "$(curl -s -x socks5h://127.0.0.1:1080 -I http://google.com | sed -n 's/^[Dd]ate: //p')"
   ```
2. Laptop: log in with a reverse SOCKS proxy and keep this session open. Inside it, the Pi reaches the internet
   through the laptop at `127.0.0.1:1080`:
   ```
   ssh -R 1080 user@$PI
   ```
3. Pi (in that session): point apt and git at it. Git uses it for `https://` remotes only:
   ```
   printf 'Acquire::http::Proxy "socks5h://127.0.0.1:1080";\nAcquire::https::Proxy "socks5h://127.0.0.1:1080";\n' | sudo tee /etc/apt/apt.conf.d/90tunnel
   git config --global http.proxy socks5h://127.0.0.1:1080
   sudo apt update
   ```
4. Pi: update and rebuild c5div:
   ```
   cd ~/c5div-src          # or wherever the clone is
   git remote set-url origin https://github.com/r-u-t-r-A/c5div-rx.git
   git pull
   sudo ./pi/install.sh    # apt, build, install, restarts the service
   ```
5. Pi: when done, remove the proxy settings (apt and git fail without the SSH session otherwise):
   ```
   sudo rm /etc/apt/apt.conf.d/90tunnel
   git config --global --unset http.proxy
   ```

### Option B: the Pi joins a Wi-Fi with internet for a while

Phone hotspot or home Wi-Fi. This drops the Pi's own network, so the SSH session ends.

1. Pi (falls back to its own network if joining fails; the connection is `c5div-ap` if made with `setup-ap.sh`):
   ```
   sudo sh -c 'nmcli dev wifi connect "SSID" password "PASSWORD" || nmcli con up Hotspot'
   ```
2. Laptop: join the same Wi-Fi, then `ssh user@<pi-hostname>.local` and run step 4 of option A (no proxy needed).
3. Pi: back to its own network:
   ```
   sudo nmcli con up Hotspot
   ```

## Streaming to ffplay or VLC

Ports 80 and 8080. The web output must be on (with `-o jumpers`: GPIO5 jumper fitted).

MJPEG (every build):
```
ffplay -f mpjpeg -fflags nobuffer -flags low_delay -framedrop http://$PI/stream.mjpg
vlc --demux=mjpeg --network-caching=100 http://$PI/stream.mjpg
```

H.264 (needs a build with H.264 and the Pi's hardware encoder):
```
ffplay -f h264 -framerate 60 -fflags nobuffer -flags low_delay -framedrop http://$PI/stream.h264
vlc --demux=h264 --network-caching=100 http://$PI/stream.h264
```
or `ffplay -fflags nobuffer http://$PI/stream.mp4`.

Give the format explicitly (`-f mpjpeg`, `-f h264`, `--demux`): left to guess, the players often fail on these
streams. The raw H.264 stream has no timestamps: ffplay plays it at `-framerate` (default 25), so with 60 it shows
each picture as soon as it arrives instead of running behind or stuttering.

## When a stream does not open

1. Laptop: is the server there?
   ```
   curl -s --max-time 3 http://$PI/status.json; echo
   ```
   JSON: the server is fine. "Connection refused": the web output is off (GPIO5 jumper, or `-o` in
   `/etc/default/c5div`).
2. Laptop: what does the stream answer?
   ```
   curl -s -D - -o /dev/null --max-time 3 http://$PI/stream.h264
   ```
   - `404`: an old build without H.264. Update it (option A, step 4).
   - `503 H.264 not available`: no hardware encoder found. Check `ls /dev/video11` on the Pi.
   - `503 H.264 encoder not running`: the encoder was found but did not start. See step 3.
   - `200` with `video/h264`: the server works; the problem is in the player command.
3. Pi: the log:
   ```
   journalctl -u c5div -n 50 | grep -iE "web|h264"
   ```
   Expected: `web output: ... (H.264 hardware ...)` and `h264: /dev/video11, 720x576 ...`.
