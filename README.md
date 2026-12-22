<p align="center">
  <img src="docs/banner.jpg" width="100%" alt="HexaMotion: the motion controller inside HexaStudio">
</p>

<p align="center">
  <a href="https://github.com/hexakinetica/HexaStudio-Desktop/raw/main/installer/HexaStudioDesktop-Setup.zip"><img src="docs/download.png" height="52" alt="Download HexaStudio for Windows"></a>
  &nbsp;
  <a href="https://www.youtube.com/@hexakinetica"><img src="docs/watch.png" height="52" alt="Watch on YouTube"></a>
</p>

<p align="center">
  HexaMotion comes inside <a href="https://github.com/hexakinetica/HexaStudio">HexaStudio</a>. There is nothing else to install.
</p>

HexaMotion turns the points you teach into robot motion. It plans every move, keeps each axis within its limits and drives a 6-axis arm 250 times a second. The simulated arm and the real one run on the same controller.

## Four ways to move

<table>
  <tr>
    <td width="50%"><img src="docs/ptp.png" alt="PTP: a free path between two points"></td>
    <td width="50%"><img src="docs/lin.png" alt="LIN: a straight line between two points"></td>
  </tr>
  <tr>
    <td valign="top"><b>PTP.</b> The fastest way from one pose to the next. The path between them is free.</td>
    <td valign="top"><b>LIN.</b> A straight line at the speed you set.</td>
  </tr>
  <tr>
    <td><img src="docs/circ.png" alt="CIRC: a full circle through three points"></td>
    <td><img src="docs/spline.png" alt="SPLINE: a smooth curve through five points"></td>
  </tr>
  <tr>
    <td valign="top"><b>CIRC.</b> An arc through three points, or a full circle with the tool turning along it.</td>
    <td valign="top"><b>SPLINE.</b> One smooth curve through all its points.</td>
  </tr>
</table>

## What it does

- Checks a whole program before the first move: reach, speed, the floor and the arm itself.
- Rounds the corners between moves without stopping.
- Switches outputs at a point or while passing it.
- Runs counters, conditions, waits and subprograms.
- Works in tool and base frames.

## Source code

The source code of HexaMotion used to be public. For security reasons it is now available only on request: write to [contact@hexakinetica.com](mailto:contact@hexakinetica.com).

<br>

<p align="center">
  <a href="https://www.hexakinetica.com">hexakinetica.com</a> &nbsp;·&nbsp;
  <a href="https://www.youtube.com/@hexakinetica">YouTube</a> &nbsp;·&nbsp;
  <a href="mailto:contact@hexakinetica.com">contact@hexakinetica.com</a>
</p>
