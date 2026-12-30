# pizzasat
Our precious radio study group likes satellites. We want to make a working model.

# v0.1
This is the first working prototype satellite that wont even work in space.

## Hardware used
 - RS41-SG with STM32F100C8T6
 - Si4032 TX module
 - RS41-SG sensor boom for measuring

## Software
 - Code written and built in ArduinoIDE
 - [cadu.py](cadu.py) written in VSCode
 - things for the flowgraph were made with GNU Radio Companion (GRC for short)
 - [Pizzasat.json](Pizzasat.json) is intended to use with SatDump 2.0.0 or newer
 - I also included the working flowgraphs for the next revision that transmits either BPSK or OQPSK, but it's not used in this revision.

## Disclaimer
This thing is not a satellite, more like a modulation test. Do not leave it in space!

## what Pizzasat does
Pizzasat successfully turns on, gets data from the sensor boom and many things on the PCB, and transmits it down in GFSK modulation on 434.500MHz.

### Modulation
- 70ksym/s GFSK
  - (around 94kHz bandwidth)
- CCSDS framing
- Reed-solomon
- Viterbi
- Parity frame
- Test signals before data transmission so the SatDump GFSK deframer can sync
- NRZ-M
- CCSDS Randomizer

### Transmission
Pizzasat sends TLM around every 10 seconds with a test signal and after that the TLM.

### Decoding
You need to put [Pizzasat.json](Pizzasat.json) into SatDump's (or GobDump's) `resources/pipelines/` folder and restart the decoding software.
After that at the live decoding, you select `Pizzasat GFSK TLM` pipeline and start the decoder.
When the signal starts, it'll lock onto it and decode it into the desired live output folder.
Since I'm lazy to make a product decoder for Satdump, you need to run [cadu.py](cadu.py) in ths live output folder, and it'll make a new folder where it's going to put `tlm.txt`.

### TODO for v0.2
- get an IQ modulator so I can transmit PSK
- two-way communication between the sat and ground station (impossible on v0.1)
- send pictures from a camera or upload pictures to the sat that it'll transmit
# Pizzasat
Our precious radio study group likes satellites. We want to make a working model.

# How it works
Main branch will be synchronized with the newest files.
All versions are in separate branches.
