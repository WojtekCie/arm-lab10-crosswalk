# Common GPU choice for the scripts in this folder (to be sourced).
# Sets the array "gpu" (docker run arguments) and the string "gpu_name".

gpu=(--device /dev/dri)
if nvidia-smi >/dev/null 2>&1 && docker info --format '{{json .Runtimes}}' | grep -q '"nvidia"'; then
    gpu_name="NVIDIA"
    # Hybrid laptop: without the last two variables OpenGL would pick Intel.
    gpu+=(--runtime=nvidia --gpus all
          -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all
          -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
else
    gpu_name="Intel (NVIDIA not available on the host or in Docker)"
fi
