# Knife angle guide (M5StickS3)

A small gadget that straps to your knife handle and shows the sharpening angle while you move. It hums a steady
note when you hold the right angle, so you can keep your eyes on the blade.

You do not need to know how to program. Plan about 30 minutes for the first setup.

## What you need

- An **M5StickS3**. Older sticks (M5StickC, C Plus, C Plus2) do not work.
- A **USB-C cable that carries data**. Some charging cables do not.
- A computer with Windows, macOS or Linux
- Two tight rubber bands or a hook-and-loop strap, and cling film if you use water stones

## 1. Put the program on the stick

You do this once. It replaces the demo that is on the stick now.

1. Install [Visual Studio Code](https://code.visualstudio.com/), a free editor.
2. Open it. Click the **Extensions** icon on the left (four squares), search for **PlatformIO IDE** and click
   **Install**. Wait until it says it is finished, and restart the editor if it asks.
3. On this page click the green **Code** button, then **Download ZIP**. Unzip the file.
4. In Visual Studio Code choose **File > Open Folder** and pick the unzipped folder, the one that has `platformio.ini`
   in it. If it asks whether you trust the authors, choose yes to continue.
5. Connect the stick with the USB cable.
6. Click the small **arrow (→)** in the bar at the very bottom of the window. Its name is "PlatformIO: Upload".
7. Wait for **SUCCESS**. The first time takes several minutes, because it downloads the tools it needs.

The stick now shows a menu that starts with **Sharpen**. If not, press the power button once.

## 2. Learn the buttons

The big button on the front is **A**. The button on the side is **B**.

| Where | Button | What it does |
|---|---|---|
| Menu | B | Next line |
| Menu | A | Choose |
| Anywhere | hold A | Back to the menu |
| While sharpening | A | Sound on or off |
| While sharpening | B | Target angle up by 1 (after 40 it starts again at 5) |
| While sharpening | hold B | Start again with laying the blade flat |

## 3. Calibrate (once)

This teaches the stick which way is down. Do it before you strap it to a knife.

1. In the menu choose **Calibrate**.
2. Rest the stick on each of its six sides, one after the other. Keep it still until it beeps. Lean it against
   something if it will not stand.
3. Now lean it at about 45 degrees, for example against a book, and wait for the beep. Do this in different directions
   until all six boxes are green. You need at least three.
4. It says **Saved**. If it says **Check failed**, press A and calibrate again.

## 4. Set your angle

Choose **Target angle**. A is up, B is down, hold A to save. It starts at 15 degrees per side. If you do not know your
knife's angle, look it up on the maker's website.

## 5. Level the stone

Choose **Level the stone** and follow the screen: lay the stick on the stone, press A, turn it half a turn, press A.
Put paper or card under the low end until the number is under 0.2.

## 6. Strap it to the knife

- Put it on the **handle**, close to the blade. Any direction works. If the text is upside down, choose **Flip screen**.
- Do not put it on the side of the blade. It would hit the stone.
- It must not move at all. A strap that slips gives a wrong angle.
- Keep the edge away from you while you fit it. For water stones, wrap the stick in cling film.

## 7. Sharpen

1. Choose **Sharpen**.
2. Lay one side of the blade flat on the stone, with the handle past the edge of the stone. Hold still and press A.
3. Turn the knife over, lay it flat and press A.
4. Start sharpening and watch the color or listen:

| Color | Meaning |
|---|---|
| Green, steady note | Within 1 degree of your target |
| Yellow | Within 2 degrees |
| Red | More than 2 degrees off |

The screen says **raise the spine** or **lower the spine**. The spine is the thick back of the blade. The note goes
up when the spine is too high and down when it is too low.

At the bottom you see the number of passes, the average angle and the spread for each side.

**Knife with only one sharpened side, or a rounded blade?** At step 3 hold B instead. Each time you turn the
knife over, hold B, lay the new side flat, press A, then hold B again.

## Check that it is right

Lay the blade flat on the stone at any time and hold still for 3 seconds. It should show almost 0. Above 0.5, check the
strap, then hold B to start again.

You can also choose **Accuracy test**: put the stick on a flat ruler, press A, then prop one end up on something you can
measure. The screen shows how high a 200 mm length should rise.

## Problems

| What you see | What to do |
|---|---|
| Upload fails, or no port is found | Try another USB cable. Then hold the power button until the green light inside flashes, let go, and upload again. |
| `Not calibrated yet` | Do step 3 |
| `Turn the knife over` | You pressed A on the same side twice |
| `Not flat. Try again` | Lay the blade fully flat, keep still and press A |
| `strap moved? hold B: zero` | Tighten the strap, then hold B |
| `Motion sensor not found` | Check that you have an M5StickS3 and not an older model |
| It turned itself off | It does that after 10 minutes without movement |

## Go back to the original program

Use [M5Burner](https://docs.m5stack.com/en/uiflow/m5burner/intro) to put the factory StickS3 firmware back.

## More

[Technical details](docs/DETAILS.md): the math, the simulator and the source files. MIT license, see [LICENSE](LICENSE).
