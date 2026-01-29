#!/usr/bin/env bash
# YDM-SLAM Configuration Loader
# Loads configuration from YAML and exports as environment variables
# Usage: source config/load_ydm_config.sh [config_name]

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

# Default config
CONFIG_NAME="${1:-gazebo}"
CONFIG_FILE="$PROJECT_ROOT/config/ydm_slam_${CONFIG_NAME}.yaml"

if [[ ! -f "$CONFIG_FILE" ]]; then
    echo "❌ Config file not found: $CONFIG_FILE"
    echo "Available configs:"
    ls -1 "$PROJECT_ROOT/config"/ydm_slam_*.yaml 2>/dev/null | xargs -n1 basename | sed 's/ydm_slam_//;s/.yaml//' || echo "  (none)"
    return 1 2>/dev/null || exit 1
fi

echo "📋 Loading YDM-SLAM configuration: $CONFIG_NAME"
echo "   File: $CONFIG_FILE"

# Function to parse YAML and export environment variables
# This is a simple parser - for complex YAML, consider using yq or python
parse_yaml() {
    local yaml_file=$1
    local prefix=$2
    local s='[[:space:]]*'
    local w='[a-zA-Z0-9_]*'
    local fs=$(echo @|tr @ '\034')

    sed -ne "s|^\($s\):|\1|" \
         -e "s|^\($s\)\($w\)$s:$s[\"']\(.*\)[\"']$s\$|\1$fs\2$fs\3|p" \
         -e "s|^\($s\)\($w\)$s:$s\(.*\)$s\$|\1$fs\2$fs\3|p" "$yaml_file" |
    awk -F$fs '{
        indent = length($1)/2;
        vname[indent] = $2;
        for (i in vname) {if (i > indent) {delete vname[i]}}
        if (length($3) > 0) {
            vn=""; for (i=0; i<indent; i++) {vn=(vn)(vname[i])("_")}
            printf("%s%s%s=\"%s\"\n", "'$prefix'",vn, $2, $3);
        }
    }'
}

# Export configuration as YDM_* environment variables
export_config() {
    local config_file=$1

    # Parse YAML and export variables
    while IFS='=' read -r key value; do
        # Convert key to uppercase and replace - with _
        key=$(echo "$key" | tr '[:lower:]' '[:upper:]' | tr '-' '_')

        # Remove quotes from value
        value=$(echo "$value" | sed 's/^"//;s/"$//')

        # Skip comments and empty lines
        [[ "$key" =~ ^#.*$ ]] && continue
        [[ -z "$key" ]] && continue

        # Export as YDM_* variable
        export "$key=$value"
    done < <(parse_yaml "$config_file" "YDM_")
}

# Load configuration
export_config "$CONFIG_FILE"

# Set paths relative to project root
export YDM_YOLO_MODEL_PATH="$PROJECT_ROOT/${YDM_YOLO_MODEL_PATH:-models/yolo11s-seg.onnx}"
export YDM_FLOW_NET_MODEL_PATH="$PROJECT_ROOT/${YDM_FLOW_NET_MODEL_PATH:-FastFlowNet/export/fastflownet_things3d_dynamic.onnx}"

# Convert boolean strings to 0/1
convert_bool() {
    local var_name=$1
    local var_value="${!var_name:-}"

    case "${var_value,,}" in
        true|yes|1) export "$var_name=1" ;;
        false|no|0) export "$var_name=0" ;;
    esac
}

# Convert all boolean variables
for var in $(env | grep '^YDM_' | cut -d= -f1); do
    convert_bool "$var"
done

echo "✅ Configuration loaded successfully"
echo ""
echo "Key settings:"
echo "  YOLO Model: ${YDM_YOLO_MODEL_PATH##*/}"
echo "  FlowNet Model: ${YDM_FLOW_NET_MODEL_PATH##*/}"
echo "  ROS Enabled: ${YDM_ROS_ENABLED:-0}"
echo "  Dynamic Prob Tau: ${YDM_DYNAMIC_PROB_TAU_DROP:-0.55}"
echo "  Depth Range: ${YDM_DEPTH_MIN_DEPTH:-0.1}m - ${YDM_DEPTH_MAX_DEPTH:-4.8}m"
echo ""
