# System Overview
The following diagram outlines the protocols and mediums that communications take within the AUV.

![AUV System Diagram](../diagrams/systemdiagram.png "System Diagram as of 11/23/26, made for PDR")

The middle layer uses MAVROS so that:
- Core functionality nodes, FCU and FDR can ignore translation to other side's protocol
    - Less dependencies
    - No need to individually reimplement translation in every node
- Each part on each side of the middle layer can maintain their own consistent communication protocol
- Errors can be caught before they are inputs to functionality on either side