# Sourced by run_trial.sh for traversability_oracle: traversability_semantic with the
# VLM replaced by the world's true labels (vlm_logged.py --oracle), the same latency,
# the same detector gate, the same fusion rule and costmaps. The ceiling for what a
# perfect VLM could do with this pipeline.
ORACLE_ARGS="--oracle ${WORLD_JSON:-$T/cluttered_items.json}"
source "$T/start_extra_traversability_semantic.sh"
