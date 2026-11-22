# FPGA E&M

A project that allows me to explore using an FPGA (DE10-Nano board) for simulating the Maxwell–Heaviside equations. Currently this project uses FDTD methods to compute a 2D simulation on a 256×256 grid. The output can be seen over the HDMI output or captured by the server application, which communicates over the USB-Blaster II port.

![HDMI output: double slit (Verilator render of the 1280×720 frame, step 1200)](assets/hdmi_double_slit.png)

![Server web UI: live view of two fibers with a 6-cell gap, running on the board](assets/server_live_view.png)

This is a very early and fast attempt. The build tools definitely need some help to make the best use of time. Currently it is just a simple system that allows for a split between scene updates and simulation updates. Scenes only need to update memory values, so they are massively quicker to create and upload. Logic changes that require refitting take much longer, as we are near capacity on DSPs and M10Ks and Quartus handles that slowly.
