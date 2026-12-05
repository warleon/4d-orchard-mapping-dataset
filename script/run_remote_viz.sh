#!/usr/bin/env bash
# Runs a roslaunch pipeline on anthony-gpu and views it locally in rviz,
# tunneled over sshuttle - the whole manual workflow from this project's
# remote-GPU grape-dataset work, wrapped into one script. See the launch
# files under launch/ for what's available (semantic_pointcloud_grape.launch,
# mapping_ouster_grape.launch, etc.) and their own doc="..." args.
#
# Usage:
#   script/run_remote_viz.sh [options] <launch_file> [roslaunch_arg...]
#
# Options:
#   -r, --rviz-config FILE   rviz config to open locally (default:
#                            config/rviz/semantic_pointcloud.rviz)
#   -n, --no-rviz            bring up the remote pipeline + tunnel, skip
#                            launching rviz (e.g. if you'll drive rviz
#                            yourself, or just want the data flowing)
#   -k, --no-tunnel          skip sshuttle - use when it's already running
#                            in another terminal
#   -h, --help               show this help and exit
#
# Example:
#   script/run_remote_viz.sh semantic_pointcloud_grape.launch rate:=0.2 \
#     data_bag:=/home/ubuntu/repos/rosbag_compressed_2022-09-15-14-23-20.bag
#
# Requires: the "anthony-gpu" ssh host alias (and its AWS SSM ProxyCommand
# setup), and nix (for `nix shell nixpkgs#sshuttle`). The remote pipeline and
# the sshuttle tunnel (daemonized, see /tmp/run_remote_viz_sshuttle.pid) both
# keep running in the background after this script exits (Ctrl+C only stops
# rviz) - rerun with --no-rviz --no-tunnel later to just reattach, or kill
# them yourself over ssh/locally.

set -euo pipefail

SSH_HOST="anthony-gpu"
REMOTE_REPO="~/repos/4d-orchard-mapping-dataset"
REMOTE_IP="172.31.1.233"   # anthony-gpu's private IP - advertised via ROS_IP
                           # so remote nodes are reachable through the tunnel
INSTANCE_ID="i-05151ab6735fec5a4"
LOCAL_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

RVIZ_CONFIG=""
SKIP_RVIZ=0
SKIP_TUNNEL=0

usage() { sed -n '2,29p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    -r|--rviz-config) RVIZ_CONFIG="$2"; shift 2 ;;
    -n|--no-rviz) SKIP_RVIZ=1; shift ;;
    -k|--no-tunnel) SKIP_TUNNEL=1; shift ;;
    -h|--help) usage; exit 0 ;;
    --) shift; break ;;
    -*) echo "unknown option: $1" >&2; usage; exit 1 ;;
    *) break ;;
  esac
done

if [[ $# -lt 1 ]]; then
  echo "error: missing <launch_file>" >&2
  usage
  exit 1
fi

LAUNCH_FILE="$1"
shift
LAUNCH_ARGS=("$@")

if [[ "$LAUNCH_FILE" != */* ]]; then
  # roslaunch rejects a bare filename with no '/' ("is not a launch file
  # name") - every launch file this script is documented to take lives
  # under launch/, so fill that in for the usual "just the filename" usage
  LAUNCH_FILE="launch/$LAUNCH_FILE"
fi

if [[ -z "$RVIZ_CONFIG" ]]; then
  # default to the rviz config named after the launch file (e.g.
  # view_grape_bag.launch -> config/rviz/view_grape_bag.rviz) if one exists,
  # since each launch file under launch/ generally has its own dedicated
  # config - falling back to semantic_pointcloud.rviz otherwise, this
  # script's long-standing default
  CANDIDATE="config/rviz/$(basename "$LAUNCH_FILE" .launch).rviz"
  if [[ -f "$LOCAL_REPO/$CANDIDATE" ]]; then
    RVIZ_CONFIG="$CANDIDATE"
  else
    RVIZ_CONFIG="config/rviz/semantic_pointcloud.rviz"
  fi
fi

ssh_remote() {
  # retries transient SSM-tunnel failures (exit 255, e.g. "Plugin with name
  # Port not found" from a momentarily flaky SSM agent) - set -e means a
  # single bad roll here would otherwise kill the whole script even though
  # the next attempt typically succeeds seconds later
  local attempt
  for attempt in 1 2 3 4 5; do
    if env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH ssh "$SSH_HOST" "$@"; then
      return 0
    fi
    local status=$?
    if [[ "$status" -ne 255 || "$attempt" -eq 5 ]]; then
      return "$status"
    fi
    echo "    ssh attempt $attempt failed (transient SSM error?), retrying in 3s" >&2
    sleep 3
  done
}

echo "==> checking anthony-gpu instance state"
STATE="$(env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH \
  AWS_PROFILE=anthony-gpu AWS_REGION=us-east-2 \
  aws ec2 describe-instances --instance-ids "$INSTANCE_ID" \
  --query 'Reservations[0].Instances[0].State.Name' --output text)"

if [[ "$STATE" != "running" ]]; then
  echo "==> instance is '$STATE', starting it"
  env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH \
    AWS_PROFILE=anthony-gpu AWS_REGION=us-east-2 \
    aws ec2 start-instances --instance-ids "$INSTANCE_ID" >/dev/null
  env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH \
    AWS_PROFILE=anthony-gpu AWS_REGION=us-east-2 \
    aws ec2 wait instance-running --instance-ids "$INSTANCE_ID"
  echo "==> waiting for ssh"
  until ssh_remote -o ConnectTimeout=5 -o BatchMode=yes true 2>/dev/null; do
    sleep 5
  done
fi
echo "==> instance up, ssh reachable"

echo "==> stopping any leftover ROS processes on remote"
ssh_remote 'pkill -9 -f "roslaunch|rosmaster|rosout|laserMapping|run_mapping_online|data_bag_player|zed_front_decompress|semantic_pointcloud_node|rosbag|extract_image|image_transport/republish" 2>/dev/null; true'
sleep 1

echo "==> launching $LAUNCH_FILE on remote (args: ${LAUNCH_ARGS[*]:-none})"
REMOTE_LOG="/tmp/run_remote_viz_$(date +%s).log"
ssh_remote "
  cd $REMOTE_REPO
  setsid nohup env ROS_IP=$REMOTE_IP nix --extra-experimental-features 'nix-command flakes' develop ./flake --command bash -c '
    source ws/devel/setup.bash 2>/dev/null
    export ROS_IP=$REMOTE_IP
    roslaunch $LAUNCH_FILE rviz:=false ${LAUNCH_ARGS[*]}
  ' > $REMOTE_LOG 2>&1 < /dev/null &
  disown
"
echo "    remote log: $REMOTE_LOG (tail it over ssh if something looks wrong)"

echo "==> waiting for remote ROS master to listen on :11311"
until ssh_remote 'ss -tlnp 2>/dev/null | grep -q 11311' 2>/dev/null; do
  sleep 3
done
echo "==> master is up"

SSHUTTLE_PIDFILE=/tmp/run_remote_viz_sshuttle.pid
if [[ "$SKIP_TUNNEL" -eq 0 ]]; then
  # Always start a fresh tunnel rather than reusing an old one. --method
  # auto (nft on this host) has a known sshuttle bug where its connection
  # tracking marks a channel closed under load/idle and silently drops
  # traffic for it afterward (visible as "closed channel N got
  # cmd=TCP_DATA" spam in `journalctl -t sshuttle`) - this isn't limited to
  # the original bulk-transfer symptom: a tunnel reused across many runs
  # over hours degraded to refusing every new XMLRPC write outright, even
  # though a simple TCP-connect health check still passed (the connect
  # itself succeeds; it's only writes on top of the proxied session that
  # get refused once the channel's been reaped). --method tproxy was tried
  # as a fix but installed no firewall rules at all on this host (nothing
  # tproxy-related in `nft list ruleset` despite xt_TPROXY being loaded)
  # and broke routing entirely, so auto (the default) stays here until
  # tproxy's setup failure on this host is actually root-caused - starting
  # a fresh, short-lived tunnel per run is the workaround in the meantime.
  if [[ -f "$SSHUTTLE_PIDFILE" ]] && sudo kill -0 "$(cat "$SSHUTTLE_PIDFILE")" 2>/dev/null; then
    echo "==> stopping existing tunnel (pid $(cat "$SSHUTTLE_PIDFILE")) to start a fresh one"
    sudo kill "$(cat "$SSHUTTLE_PIDFILE")" 2>/dev/null || true
    sleep 1
  fi
  rm -f "$SSHUTTLE_PIDFILE"
  echo "==> starting sshuttle tunnel to $REMOTE_IP (needs sudo)"
  nix --extra-experimental-features "nix-command flakes" shell nixpkgs#sshuttle --command \
    sudo env AWS_CONFIG_FILE="$HOME/.aws/config" AWS_SHARED_CREDENTIALS_FILE="$HOME/.aws/credentials" \
    sshuttle -r "$SSH_HOST" "$REMOTE_IP/32" \
    --ssh-cmd "ssh -F $HOME/.ssh/config -i $HOME/.ssh/anthony-gpu-key" \
    -D --pidfile="$SSHUTTLE_PIDFILE"
  echo "    tunnel backgrounded (pidfile: $SSHUTTLE_PIDFILE)"
  sleep 2
fi

export ROS_MASTER_URI="http://$REMOTE_IP:11311"

echo "==> waiting for topics to be reachable through the tunnel"
cd "$LOCAL_REPO"
# Run the local half through `nix develop ./flake --command ...` directly
# rather than relying on direnv's cached env (as the rest of this script
# did before) - nix-direnv here has repeatedly kept serving a stale
# ROS_PACKAGE_PATH after a flake.nix edit (e.g. adding
# compressed-image-transport) even across `direnv reload` / new shells,
# for reasons not fully root-caused. The remote roslaunch invocation
# above already goes through `nix develop` directly for the same reason
# and has never had this problem - do the same here for consistency, and
# because rviz silently missing a plugin (showing e.g. "No Image" instead
# of an error) makes a stale env otherwise hard to notice.
NIX_DEV() {
  # The devshell forces ROS_MASTER_URI back to the ROS default
  # (http://localhost:11311) as it's constructed - e.g. a makeWrapper --set
  # baked into a nix-ros-overlay package - so exporting it before `nix
  # develop` is a no-op; it has to be (re)exported *inside* the --command,
  # after the shell is built, to actually stick.
  nix --extra-experimental-features "nix-command flakes" develop ./flake --command \
    bash -c 'export ROS_MASTER_URI="$1"; shift; exec "$@"' bash "$ROS_MASTER_URI" "$@"
}

TOPICS_REACHABLE=0
for _ in $(seq 1 20); do
  if NIX_DEV timeout 5 rostopic list >/dev/null 2>&1; then
    echo "==> topics reachable"
    TOPICS_REACHABLE=1
    break
  fi
  sleep 3
done

if [[ "$TOPICS_REACHABLE" -eq 0 ]]; then
  echo "==> error: topics never became reachable through the tunnel (ROS_MASTER_URI=$ROS_MASTER_URI)" >&2
  echo "    check the remote log and tunnel before retrying" >&2
  exit 1
fi

if [[ "$SKIP_RVIZ" -eq 0 ]]; then
  echo "==> launching local rviz ($RVIZ_CONFIG)"
  NIX_DEV nixGLIntel rviz -d "$RVIZ_CONFIG"
else
  echo "==> --no-rviz set; skipping. ROS_MASTER_URI=$ROS_MASTER_URI"
fi
