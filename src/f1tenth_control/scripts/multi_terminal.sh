set -e

VENV = "./.venv"
SESSION_NAME = "f1tenth_control"
CMD_MAIN="$PACKAGE_NAME"
CMD_TERM_1="python3 worker1.py" # change these to the commands you are running
CMD_TERM_2="tail -f app.log" # change these to the commands you are running
CMD_TERM_3="htop" # change these to the commands you are running

# run this if the jetson doesn't have tmuxx installed
# sudo apt-get install -y tmux

python3 -m venv "$VENV"
source "$VENV_DIR/bin/activate"
#do things you need to do in the venv
python3 -m build
deactivate

tmux kill-session-t "$SESSION_NAME" 2>/dev/null || true

tmux new-session -d -s "$SESSION_NAME" -n "Workspace" "export PATH=\"$HOME/.local/bin:\$PATH\"; $PACKAGE_NAME; exec bash"

# Split window to create Terminal 1 (Pane 1)
tmux split-window -h -t "$SESSION_NAME" "$CMD_TERM_1 ; exec bash"
tmux split-window -v -t "$SESSION_NAME:0.0" "$CMD_TERM_2 ; exec bash"
tmux split-window -v -t "$SESSION_NAME:0.1" "$CMD_TERM_3 ; exec bash"

tmux select-layout -t "$SESSION_NAME" tiled
tmux attach-session -t "$SESSION_NAME"


