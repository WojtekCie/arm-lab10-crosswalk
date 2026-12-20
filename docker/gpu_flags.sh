# Wspólny wybór karty dla skryptów z tego katalogu (plik do "source").
# Ustawia tablicę "gpu" (argumenty docker run) i napis "gpu_name".

gpu=(--device /dev/dri)
if nvidia-smi >/dev/null 2>&1 && docker info --format '{{json .Runtimes}}' | grep -q '"nvidia"'; then
    gpu_name="NVIDIA"
    # Laptop hybrydowy: bez dwóch ostatnich zmiennych OpenGL wybrałby Intela.
    gpu+=(--runtime=nvidia --gpus all
          -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all
          -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
else
    gpu_name="Intel (NVIDIA niedostępna na hoście albo w Dockerze)"
fi
