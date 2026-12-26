# WALL-E SD card backup

Private. Written by `ros2_ws/src/walle_bringup/scripts/backup.sh` in the
robot repo (adhossain/wall-e2.0), about once a day from the Pi's crontab (checked hourly, runs when the last good backup is over 20 h old).

| Folder | What | Goes back to |
|---|---|---|
| `claude/project/` | Claude Code conversations (`*.jsonl.gz`) and memory for the wall-e project | `~/.claude/projects/-home-adnan-wall-e/` |
| `claude/settings.json` | Claude Code settings | `~/.claude/settings.json` |
| `walle/` | calibration.json, huskylens.json, ir_keymap.json, web certs | `~/.walle/` |
| `system/` | reference only: boot config, systemd units, crontab, package lists | compare, don't copy blindly |

Not in here on purpose: the Claude login, the GitHub token, SSH keys, the
Wi-Fi password, pasted images.

## Restoring onto a new SD card

1. Flash Ubuntu 24.04 (Raspberry Pi Imager). User **adnan**, and enter the
   Wi-Fi name and password in the Imager settings.
2. Clone the robot repo to the **same path**:
   `git clone https://github.com/adhossain/wall-e2.0 /home/adnan/wall-e`
   (Claude Code finds the conversations by that path.)
3. If Claude Code does the setup, give it passwordless sudo first (the old
   `/etc/sudoers.d/claude` is not backed up):
   `echo "adnan ALL=(ALL) NOPASSWD:ALL" | sudo tee /etc/sudoers.d/claude && sudo chmod 440 /etc/sudoers.d/claude`
   Then run `ros2_ws/camera/setup_camera.sh` (ROS 2 + libcamera, ~1 h) and
   `ros2_ws/src/walle_bringup/scripts/setup_pi.sh` (builds the workspace).
   Piper voices and the Vosk model are not backed up: download them again
   (README.md, Voice). The Gemini key goes back in `~/.walle/gemini_key`.
4. Clone this repo and put things back:

   ```bash
   gh auth login
   gh repo clone adhossain/wall-e-backup ~/wall-e-backup
   cd ~/wall-e-backup
   mkdir -p ~/.walle ~/.claude/projects/-home-adnan-wall-e
   rsync -a walle/ ~/.walle/
   rsync -a claude/project/ ~/.claude/projects/-home-adnan-wall-e/
   find ~/.claude/projects/-home-adnan-wall-e -name '*.jsonl.gz' -exec gunzip -f {} +
   cp claude/settings.json ~/.claude/
   ```

5. Install Claude Code, log in, open `/home/adnan/wall-e` in VS Code: the old
   conversations are in the past-sessions list (`claude --resume` in a terminal),
   and the memory loads by itself.
6. Put the daily backup back: `crontab system/crontab.txt` (or add the line
   from it).
7. Reboot, then check the calibration in the web console's Settings tab.

The sound board's setup is not backed up: re-run
`ros2_ws/src/walle_bringup/scripts/audio_setup.sh` (twice, with a reboot between).
