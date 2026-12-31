MBot serial communication

The Pico runs src/listener.c on core 1. The listener reads USB interface 1,
checks the frame header and payload checksums, then dispatches the received
bytes to the callback registered for the topic.

The topic IDs in ../src/mbot_channels.h must match the host serial bridge.
See ../src/mbot_comms.c for message types and callback registration.
