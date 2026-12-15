"""UDP port numbers from the Zeroth review proposal.

The Zeroth review slide "Risks and decisions" proposes:

- port 5005 on the laptop (backend and dashboard host),
- port 5006 on the rover (ESP32 listening port).

The proposal is not frozen yet. The backend binds port 5005 by default, and the
software HIL mock rovers bind a free reply port and send telemetry back to the
backend. The real rover firmware must listen on ``ROVER_PORT`` when it is built.
"""

LAPTOP_PORT = 5005
ROVER_PORT = 5006
