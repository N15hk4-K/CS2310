### This mini-project has been made for the course CS2310 during the JUL-NOV 26 semester.
### It is a 16 bit processor, which replicates TARA16 made by Prof. Ayon Chakraborty.


### The contents in this folder.

1) The TARA16.circ file - the actual circuit.

2) TARA16_Documentation.pdf - PDF documenting the microarchitecture.

3) microcode_generator.py - generates the microcode (the control_rom.hex file, which is the input to the control rom in the main of the circuit).

4) control_rom.hex

5) tara_dump_to_hex - To separate the even-addressed bytes and the odd-addressed bytes from the memory dump.

6) progs - memory_dumps of some simple programs used to test the circuit.


### Following are the instructions to run a program on the processor.

1) Write the program in TARA assembly language and compile it in the TARA16 emulator.
(link to TARA16 emulator : https://cse.iitm.ac.in/~ayon/courses/CS2300/taracpu/)

2) Download the memory_dump.csv file from the emulator.

3) Run the tara_dump_to_hex.py file with the memory_dump.csv file as input. It gives two output files - One for the even-addressed bytes and the other for the odd-addressed bytes.
[ exact command on terminal:                          ]
[ Windows - py tara_dump_to_hex.py memory_dump.csv    ]
[ Linux - python3 tara_dump_to_hex.py memory_dump.csv ]

4) Under the Simulate tab in Logisim, select the subcircuit tara_datapath, under that select the subcircuit ram_word_mod. Load the memory_dump_even.hex file from the previous step into the upper RAM and the memory_dump_odd.hex into the lower RAM.

5) Run the simulation (Enable Clock Ticks) in Logisim. The program should execute and come to a halt successfully (only if the program written had a HLT instruction in the end).
