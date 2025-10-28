Executive Summary
-----------------
This module describes how the radio link-budget model operates within the simulation environment.The purpose of this module is to provide a basic representation of radio-link communication between spacecrafts or between spacecraft and ground stations.

Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.
The module msg connection is set by the user from python.
The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.

.. list-table:: Module I/O Messages
    :widths: 25 25 50
    :header-rows: 1

    * - Msg Variable Name
      - Msg Type
      - Description
    * - antennaOutPayload_1
      - :ref:`antennaOutMsgPayload`
      - antenna output antenna 1
    * - antennaOutPayload_1
      - :ref:`antennaOutMsgPayload`
      - antenna output antenna 2
    * - SpicePlanetStateMsgPayload
      - :ref:`spicePlanetStateMsgPayload`
      - setting antenna to [off / Rx / Tx / RxTx]
    * - linkBudgetOutPayload
      - :ref:`linkBudgetOutMsgPayload`
      - output msg description
