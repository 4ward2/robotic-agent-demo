"""robot_agent: an LLM-drivable robotic arm + depth camera demo.

Layers (each usable on its own):

- ``robot_agent.arm``     arm backends (simulator, AgileX NERO / Piper over CAN), kinematics, safety clamps
- ``robot_agent.broker``  single-owner arm daemon speaking JSON lines on TCP
- ``robot_agent.agent``   natural-language ``say`` parser and ``blocks`` programs
- ``robot_agent.camera``  Orbbec depth camera service + replay/synthetic camera
- ``robot_agent.vision``  training-free object memory and tracking demo
- ``robot_agent.mcp``     MCP servers that expose the arm and the camera to an LLM agent
"""

__version__ = "0.1.0"
