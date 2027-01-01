# SignalFill

Check the analog inputs and outputs of an I/O module, and put every number in your spreadsheet with one key.

![SignalFill beside a spreadsheet](docs/signalfill.png)

## Video

See how it works in 5 minutes. Click the picture to open the video on YouTube.

[![Watch the SignalFill video on YouTube](https://i.ytimg.com/vi/ymZWExRT6O0/maxresdefault.jpg)](https://youtu.be/ymZWExRT6O0)

## What it is for

You have an I/O module in a PLC, a test bench or another automation system, and you want to know if its analog channels are right. A handheld calibrator sends or measures the true signal. The module gives or takes the raw number over Modbus.

By hand this means: read a display, type the number in a spreadsheet, set the next value, and start again, often several hundred times. SignalFill does that part. The number appears beside the mouse pointer. You press **F9**, it is in the cell, and the next value is already on its way.

| You check | The way of the signal | The pasted number |
|---|---|---|
| Inputs | calibrator → module input → Modbus → SignalFill | the raw Modbus value |
| Outputs | SignalFill (V or mA, with your scale) → Modbus → module output → calibrator → SignalFill | the reading of the calibrator |

It pastes what it reads: there is no limit and no pass or fail, and the values of the inputs are pasted raw. Your own spreadsheet does the rest. With an optional scale, you also see the inputs in V, mA or °C while you work.

## What you need

- **A calibrator with USB** that knows the commands `SO SF SR SD MF MR OD`. The program looks for USB maker number `0B21` and a model name that starts with `CA5`. For another calibrator, change the class `Calibrator` in `signalfill.py`.
- **A module, PLC or gateway with Modbus**, by Ethernet (TCP) or by RS-485 (RTU, with a USB adapter).
- **Windows 10 or 11, or a Mac**, with Python 3.9 or newer from python.org.
- Any spreadsheet program.

## Start

First get the files: on the GitHub page press **Code**, then **Download ZIP**.

**Windows:** extract the ZIP file, then double-click `Start on Windows.bat`. The first start installs two small packages (pyserial and pynput). Windows also needs the USB driver from the maker of the calibrator.

**Mac:** open Terminal, type `bash` and a space, drag `Start on Mac.command` into the window, and press Return. At the first start, allow Terminal in System Settings → Privacy & Security, both in **Accessibility** and in **Input Monitoring**. Then start it again.

## The first check

1. **Connection:** type the IP address of the module and press **Connect**. The calibrator is found by itself.
2. **Ports:** press **+** to add one row for each input and output. Set the signal, the register and the data type from the manual of the module. Below the table, type the values to send, and the scale. Outputs need a scale, for inputs it is optional.
3. **Measure:** put the leads on the port as the picture shows, and press **Start**.
4. Click the first empty cell in your spreadsheet.
5. When the number is green, press **F9**. The number is pasted, the next cell is selected, and the next value is sent.

After the last value the signal is switched off. Move the leads to the next port and press **F9** again. If the next port uses another kind of signal, the program stops first, so that you can check the wiring.

The switch **On top** keeps the small window above your spreadsheet.

## Input signals

| Signal | The calibrator can send |
|---|---|
| V | -33 to 33 V |
| mA | -24 to 24 mA |
| PT100 | -200 to 800 °C |
| PT1000 | -200 to 630 °C |
| Thermocouple J | -210 to 1200 °C |
| Thermocouple K | -200 to 1372 °C |
| Thermocouple N | -200 to 1300 °C |
| Thermocouple R | -20 to 1767 °C |
| Thermocouple S | -20 to 1768 °C |
| Thermocouple T | -250 to 400 °C |
| Thermocouple B | 600 to 1820 °C |
| Thermocouple E | -250 to 1000 °C |

Outputs can be V (up to 55 V) or mA (up to 60 mA).

## Wiring

| You check | Sockets of the calibrator |
|---|---|
| V or mA input | FUNCTION 2: H and L |
| PT100 or PT1000 input | FUNCTION 2: H and L. With 3 wires, the single wire goes to H and the two that belong together go to L. With 4 wires, two go to H and two go to L |
| Thermocouple input | Socket A (the small plug), or H and L. Choose A or B on the Connection page |
| V output | FUNCTION 1: H and L |
| mA output | FUNCTION 1: mA and L |

For thermocouples, use cable of the same type, not copper leads. The calibrator compensates the temperature of its own socket, and the module that of its terminals. With calibrator firmware before 2.04, choose the socket on the calibrator itself.

For PT100 the module must measure with 0.1 to 3 mA, for PT1000 with 0.05 to 0.6 mA. Outside of this the value on the calibrator blinks.

## Scale of the outputs

You type the values for outputs in V or mA. The scale on the Ports page turns them into the register value. There is one scale for V outputs and one for mA outputs.

| Scale | You send | The register gets |
|---|---|---|
| 0 to 10 V = register 0 to 10 (1 to 1, the default) | 10 V | 10 |
| 0 to 10 V = register 0 to 27648 | 5 V | 13824 |
| 4 to 20 mA = register 0 to 27648 | 12 mA | 13824 |
| 0 to 10 V = register 0 to 10000 | 2.5 V | 2500 |

While a port runs, the window shows the register value too. Data types like Int16 hold only whole numbers. So at 1 to 1, 2.5 V needs Float32. If a value can't be sent well, the program says so and does not start. With a scale like 0 to 27648 it rounds to the nearest whole number, at most 0.05 % of the scale.

**From version 2.4 or older:** the values for outputs were raw register values. Now type them in V or mA, and set the scale. Old values above 55 V or 60 mA are marked in red and are not sent.

## Scale of the inputs (optional)

Inputs show the raw register value. If you type a scale below the table on the Ports page, you also see the value in V, mA or °C: in the meter, in the list and beside the mouse pointer. So you notice at once when something is wrong. **The pasted value is always the raw one.**

| Scale | The register gives | You also see |
|---|---|---|
| Register boxes empty (the default) | 13825 | nothing more |
| 4 to 20 mA = register 0 to 27648 | 13825 | 12.001 mA |
| 0 to 10 V = register 0 to 10000 | 2503 | 2.503 V |
| 0 to 100 °C = register 0 to 1000 | 253 | 25.3 °C |

There is one scale for each kind of signal. You find the numbers in the manual of the module. A wrong scale makes a good module look bad. So if a value looks strange, look at the raw value first.

## Safety

- **An output gets a real signal.** Disconnect valves, drives and everything else from it first.
- **The calibrator can send up to 33 V.** Many inputs take only 10 V. The program asks when your list goes higher.
- **What happens at Stop, at the end of a port, after an error and when you close the program:** the calibrator stops sending. An output gets the value of your list that is nearest to 0. For a 4 to 20 mA list this is 4 mA. Add 0 to the list if you want 0.
- **If a cable or the computer fails**, the program may not be able to switch off. Then it says so. Switch the signal off at the device.
- The program does not replace a calibration procedure or a certificate.

## Save the ports in a file

On the page Ports, open the drop-down **File**. **Export ports** saves all inputs and outputs with their values to send and the scales. **Import ports** replaces the ports by those of a file, and **Undo** brings the old ones back. Undo also brings back a port that you removed. So you can keep one file for each module, or write a long list in a text editor:

```ini
[Input 1]
name = AI 1
signal = V
register type = holding
register = 0
data type = int16

[Output 1]
name = AO 1
signal = mA
register = 100
data type = int16

[Values to send]
inputs V = 0 2.5 5 7.5 10
outputs mA = 4 8 12 16 20

[Output scale]
mA = 4 to 20 mA = register 0 to 27648

[Input scale]
V = 0 to 10 V = register 0 to 27648
```

The part `[Input scale]` is optional. Without it, the inputs show only raw values.

If something in the file is not known, the program says what it is and changes nothing. A wrong register or value is imported and marked in red. The IP address and the other connection settings are not in the file.

## Settings that matter

- **This computer is: Client or Server.** Client: this computer connects to the module, PLC or gateway. Server: the other system connects to this computer, writes the input values here and reads the output values from here.
- **Register** is the address in the Modbus message, and the first register is 0. If a manual counts from 1 or from 40001, subtract that number.
- **Byte order** is only important for data types with 32 bits. If the numbers make no sense, try another one.
- **Waiting time** is the shortest time before a new value can be pasted. In any case the number must first come to rest. It is green, with the word Stable, when it may be pasted. Before that it is orange. A module with a slow filter can need many seconds.
- **Shortcut key:** F9, Shift or Control. Some spreadsheet programs also recalculate with F9. If that takes long in a big file, choose Shift or Control.
- **Decimal sign:** the program uses the one of your computer, a point or a comma.

## If something does not work

| What you see | What to do |
|---|---|
| No calibrator found | Check the USB cable and the driver, and switch the calibrator on |
| The calibrator is used by another program | Close that program, or a second SignalFill |
| No answer from the IP address | Check the address, the cable, and that both are in the same network. The usual port is 502 |
| Register address does not exist | Subtract 1 from the register, or change between Holding and Input |
| The numbers make no sense | Try another data type or byte order. Also check the scale |
| The value still moves | The module has a slow filter, or a contact is loose |
| The calibrator has switched its output off | A mA loop is open, or a V output has a short circuit |
| F9 does nothing | On a laptop, press Fn and F9. If the spreadsheet runs as administrator, start SignalFill as administrator too |
| Server: the other system cannot connect | Allow Python in the firewall |
| The window does not open | Look in `signalfill_log.txt` in the same folder |

## Status

Version 2.5 is tested on real hardware and works. It is also tested with a simulated calibrator and a simulated module, on Linux, and briefly with the Windows version of Python in an emulator (Wine). The scale of the inputs is new in version 2.6 and so far tested only with simulated devices. Not every calibrator, I/O module and computer has been tried, so for the first check, connect nothing that can be damaged. Before you use it for a report, compare a few values with the display of your calibrator.

## For developers

Everything is in one file, `signalfill.py`: settings, Modbus (client and server, TCP and RTU), the calibrator, the measuring engine, the two small helper programs (the label at the pointer and the shortcut key), and the window (Tkinter).

```
pip install -r requirements.txt
python signalfill.py
python -m unittest discover tests
```

The tests need no hardware and no window, and take less than a minute. The program also runs on Linux with X11 and `xclip`.

## License

[PolyForm Noncommercial 1.0.0](LICENSE). You may use, change and share this program for free, for any noncommercial purpose. Commercial use is not allowed. It comes without any warranty. The packages pyserial and pynput are not part of this repository and have their own licenses.

**For businesses:** if you want to use SignalFill commercially, please [open a GitHub issue](https://github.com/Thapat/SignalFill/issues/new) and ask for permission first.
