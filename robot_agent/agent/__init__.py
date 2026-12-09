"""Agent layer: natural-language instructions and block programs on top of the arm broker.

- :mod:`.semantic`  ``say`` grammar (Chinese + English) and taught points
- :mod:`.blocks`    validated JSON programs (move/turn/goto/approach/if/until)
- :mod:`.executor`  ``ArmAgent``: plan -> check -> dispatch -> verify
- :mod:`.simulate`  offline kinematic scenes for programs
- :mod:`.transport` ``BrokerTransport`` (real/sim arm daemon) and ``FakeTransport`` (tests)
- :mod:`.cli`       ``python -m robot_agent.agent.cli``
"""
