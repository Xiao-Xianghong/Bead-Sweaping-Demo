#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

fetch() {
    local url="$1" target="$2"
    [[ -s "$target" ]] && return 0
    mkdir -p -- "$(dirname -- "$target")"
    curl --fail --show-error --location --retry 3 --connect-timeout 20 --output "$target.partial" "$url"
    mv -- "$target.partial" "$target"
}

piper_rev=10eb262ca3456da124c9eac08410277eece9b319
piper_asset=piper_girpper_D435
piper_url="https://raw.githubusercontent.com/agilexrobotics/agx_arm_sim/$piper_rev/agx_arm_description/urdf/USD/$piper_asset"
for file in "$piper_asset.usd" configuration/"$piper_asset"_base.usd \
    configuration/"$piper_asset"_physics.usd configuration/"$piper_asset"_robot.usd \
    configuration/"$piper_asset"_sensor.usd; do
    fetch "$piper_url/$file" "assets/$piper_asset/$file"
done
