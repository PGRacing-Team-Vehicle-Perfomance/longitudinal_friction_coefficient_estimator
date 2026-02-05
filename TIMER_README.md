# Custom Timer Web Application

A web-based timer application that allows users to customize how long a "second" should last in real time.

## Features

- **Customizable Second Duration**: Set how long each custom second should last in real seconds
- **Dual Display**: Shows both custom time elapsed and real time elapsed
- **Persistent Settings**: Uses browser localStorage to remember your custom second duration
- **Timer Controls**: Start, Stop, and Reset buttons for full control
- **Responsive Design**: Works on desktop and mobile devices
- **Beautiful UI**: Modern gradient design with smooth animations

## How to Use

1. **Open the Application**: Open `timer.html` in any modern web browser
2. **Configure Settings**:
   - Enter a value in the "Custom Second Duration" field
   - Example: Enter `2.0` to make each custom second last 2 real seconds
   - Example: Enter `0.5` to make each custom second last half a real second (timer runs faster)
   - Click "Save Settings" to save your configuration
3. **Use the Timer**:
   - Click "Start" to begin the timer
   - Click "Stop" to pause the timer
   - Click "Reset" to reset the timer to 00:00:00
4. **Monitor Progress**:
   - The large display shows "Custom Time Elapsed" (time in your custom seconds)
   - The bottom display shows "Real Time Elapsed" (actual time passed)

## Examples

### Slower Timer (1 custom second = 2 real seconds)
- Set custom second duration to `2.0`
- After 10 real seconds, the custom timer will show 5 seconds
- Use case: Time dilation experiments, meditation with extended seconds

### Faster Timer (1 custom second = 0.5 real seconds)
- Set custom second duration to `0.5`
- After 10 real seconds, the custom timer will show 20 seconds
- Use case: Accelerated time tracking, interval training

### Normal Timer (1 custom second = 1 real second)
- Set custom second duration to `1.0`
- Timer behaves like a normal stopwatch

## Technical Details

- **Pure HTML/CSS/JavaScript**: No external dependencies required
- **localStorage**: Settings persist across browser sessions
- **Update Frequency**: 50ms (20 updates per second) for smooth display
- **Browser Compatibility**: Works in all modern browsers (Chrome, Firefox, Safari, Edge)

## File Structure

```
timer.html          # Self-contained web application
TIMER_README.md     # This documentation file
```

## Screenshots

### Initial State
![Initial State](https://github.com/user-attachments/assets/6be2768f-89be-4f81-af2e-ef7f8768d7c6)

### Custom Setting (2.0 seconds)
![Custom Setting](https://github.com/user-attachments/assets/74cc8678-8dbe-4f73-9e29-bafe8725e185)

### Timer Running (Slower Mode)
![Timer Running](https://github.com/user-attachments/assets/8a68c228-09f1-4e79-b38f-7463136935f9)

### Timer Running (Faster Mode)
![Fast Mode](https://github.com/user-attachments/assets/d6b93c0d-bafb-4e6d-82de-2be8f9d6dd2e)

## License

This application is part of the slipratio repository.
