"""Single-owner arm broker.

- ``server``  ``NeroBroker``: JSON-lines TCP server used by whichever process owns the arm
- ``client``  ``BrokerClient`` + ``ra-arm`` CLI (stdlib only, never opens CAN)
- ``armd``    ``ra-armd``: headless owner daemon (simulator, NERO or Piper backend)
"""
