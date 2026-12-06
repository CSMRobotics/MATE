# Camera stream
sudo apt install -y gstreamer1.0-x \
                  gstreamer1.0-tools \
                  gstreamer1.0-plugins-base \
                  gstreamer1.0-plugins-good \
                  gstreamer1.0-plugins-bad \
                  gstreamer1.0-alsa \
                  gstreamer1.0-libav \
                  gir1.2-gstreamer-1.0 \
                  gir1.2-gst-rtsp-server-1.0 \
                  libgirepository1.0-dev \
                  libcairo2-dev
sudo apt install -y gstreamer1.0-plugins-ugly

# TKinter for camera_latency_test
sudo apt install -y python3-gi \
                python3-tk