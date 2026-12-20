# Course image (LabARM/Lab10-Problem2) + packages needed by the solution.
# Build: ./docker/build.sh
FROM arm/lab10
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-robot-localization \
        python3-scipy python3-sklearn python3-matplotlib python3-pytest ffmpeg \
    && rm -rf /var/lib/apt/lists/*
