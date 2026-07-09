# Specification: Live Matplotlib Telemetry & Step Response Graph

## Objective
Enhance the existing Tkinter GUI (`test_usb_arm.py`) to start maximized and feature an embedded Matplotlib figure in the bottom half of the screen. The graph will display real-time position telemetry (Target Setpoint vs. Actual Position) for the active tuning joint, with support for both continuous rolling monitoring and structured step-response testing.

---

## Requirements

### 1. Maximized Layout & Layout Split
* On startup, the GUI must maximize its window size automatically (`root.state('zoomed')`).
* The top half of the interface will retain the current sliders, calibration checkboxes, display labels, and PID inputs.
* The bottom half of the interface will host an embedded Matplotlib plot (`FigureCanvasTkAgg`).

### 2. Active Joint Tracking (Option A)
* The graph will dynamically plot telemetry for the joint currently selected in the **"Live PID Tuning"** dropdown (e.g., M1, M2, M3, Pitch, Roll, Z-Axis).
* If the user changes the selected joint in the dropdown, the graph axes, labels, and telemetry history must reset/switch to monitor the newly selected joint.

### 3. Continuous Telemetry Mode
* A rolling historical buffer storing target setpoints and actual encoder feedback values.
* The graph will display a sliding window showing the last **10 seconds** of data, updating at approximately 20Hz (aligned with the serial read loop).
* **Plot styling**:
  * Target setpoint: Red dashed line (`r--`).
  * Actual feedback: Lime/green solid line (`g-`).
  * Dark oscilloscope theme (e.g., black background, grey grid lines) to match the GUI aesthetics.

### 4. Step Response Testing Mode
* **Configuration Inputs**:
  * **Step Amplitude Entry**: A text field or input box to define the step displacement in degrees (positive or negative, e.g., `10.0`).
  * **Step Duration Entry**: A text field to define the step test duration in seconds (e.g., `3.0`).
* **"Trigger Step" Button**:
  * When clicked, the script will:
    1. Temporarily pause continuous rolling plot updates.
    2. Record the pre-step baseline position.
    3. Command a sudden step change to the active joint by adding the step amplitude to the current target position.
    4. Record both target and actual data for the duration specified.
    5. After completion, return the joint to its initial baseline position.
    6. Freeze and display the high-resolution step response on the Matplotlib canvas for visual analysis.
    7. Provide a button or mechanism to resume continuous rolling mode.

---

## Edge Cases to Handle
* **Invalid Input Entries**: Handle non-numeric values in the step amplitude or duration entry boxes by throwing a clean error/warning messagebox and ignoring the click.
* **Serial Disconnection**: If the serial thread is disconnected, disable the "Trigger Step" button and show a "Connection Offline" warning on the plot.
* **Mid-Test Joint Change**: If the dropdown selection is changed during an active step test, cancel the test safely, return the joint to its baseline, and reset the graph.
* **Thread Safety**: Safely pass telemetry data from the background serial thread to the Tkinter main GUI thread (using thread-safe queues or Tkinter `after` scheduler) to prevent Matplotlib rendering crashes.

---

## Definition of Done
- [ ] GUI starts up in a maximized state (`zoomed`) on Windows.
- [ ] Bottom half of the GUI successfully embeds a Matplotlib figure.
- [ ] Graph automatically switches its monitored joint when the PID Tuning dropdown selection changes.
- [ ] Continuous mode shows a rolling 10-second history of Target vs. Actual positions.
- [ ] User can specify custom step amplitudes (degrees) and durations (seconds) in GUI input fields.
- [ ] Clicking "Trigger Step" performs the physical step, returns the joint to baseline afterward, and displays the frozen step response.
- [ ] Normal control and scrolling telemetry resume cleanly when "Resume" is clicked.
- [ ] Zero Tkinter or Matplotlib threading crashes occur during repeated step testing.
