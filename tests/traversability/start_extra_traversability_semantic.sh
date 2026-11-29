# Sourced by run_trial.sh for traversability_semantic: the traversability stack
# plus the VLM labeller (feeding SemanticCostmapLayer in the local costmap) and
# its recorder.
# Ollama: TRAV_OLLAMA_URL if set (native Ubuntu: http://localhost:11434, the
# containers share the host network), else the WSL default gateway (the Windows host).
# The labeller runs through vlm_logged.py: the node's own code, with every VLM call
# (prompt, raw reply, crop) logged to $OUT/vlm.
GAIT_ARGS="-p use_semantic:=true"
source "$T/start_extra_traversability.sh"
if [ -n "${TRAV_OLLAMA_URL:-}" ]; then
    URL="$TRAV_OLLAMA_URL"
else
    URL="http://$(ip route | awk '/default/{print $3; exit}'):11434"
fi
bg env VLM_LOG_DIR="$OUT/vlm" python3 "$T/vlm_logged.py" ${ORACLE_ARGS:-} --ros-args --params-file "$T/ollama.yaml" \
    -p ollama_url:="$URL" -p dry_run:=false -p backend:=gazebo \
    > "$OUT/vlm.log" 2>&1
bg python3 "$T/record_semantic.py" "$OUT" > "$OUT/record_semantic.log" 2>&1
