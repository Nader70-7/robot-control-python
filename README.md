# robot-control-python
"""2-link planar robot arm: forward/inverse kinematics + keyboard GUI (tkinter).

Controls
  M            : switch Joint mode <-> Cartesian mode
  E            : toggle elbow-up / elbow-down (IK solution)
  R            : reset
  Joint mode     : Left/Right -> q1, Up/Down -> q2
  Cartesian mode : Left/Right -> x_TCP, Up/Down -> y_TCP
"""
import math
import tkinter as tk

L1, L2 = 1.0, 0.8          # link lengths [m]  (change to your homework values)
DQ = math.radians(2)       # joint step per key press [rad]
DX = 0.02                  # Cartesian step per key press [m]


# ---------------- Kinematics ----------------
def forward_kinematics(q1, q2):
    """q1, q2 [rad] -> x, y [m], theta [rad] of the TCP."""
    x = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)
    y = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    theta = q1 + q2
    return x, y, theta


def inverse_kinematics(x, y, elbow_up=True):
    """x, y [m] -> (q1, q2) [rad], or None if the point is unreachable."""
    c2 = (x * x + y * y - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if abs(c2) > 1.0:
        return None
    s2 = math.sqrt(1 - c2 * c2)
    if not elbow_up:
        s2 = -s2
    q2 = math.atan2(s2, c2)
    q1 = math.atan2(y, x) - math.atan2(L2 * s2, L1 + L2 * c2)
    return q1, q2


# ---------------- GUI ----------------
class App:
    SIZE, SCALE = 600, 200  # canvas px, pixels per metre

    def __init__(self, root):
        self.root = root
        root.title("2-link robot arm")
        self.canvas = tk.Canvas(root, width=self.SIZE, height=self.SIZE, bg="white")
        self.canvas.pack()
        self.info = tk.Label(root, font=("Consolas", 11), justify="left")
        self.info.pack(anchor="w")
        self.reset()
        root.bind("<Key>", self.on_key)
        root.focus_set()
        self.draw()

    def reset(self):
        self.mode = "Joint"
        self.elbow_up = True
        self.q1, self.q2 = math.radians(45), math.radians(60)
        self.msg = ""

    def on_key(self, e):
        k = e.keysym
        self.msg = ""
        if k in ("m", "M", "space"):
            self.mode = "Cartesian" if self.mode == "Joint" else "Joint"
        elif k in ("e", "E", "Return"):
            self.elbow_up = not self.elbow_up
            x, y, _ = forward_kinematics(self.q1, self.q2)
            sol = inverse_kinematics(x, y, self.elbow_up)
            if sol:
                self.q1, self.q2 = sol
        elif k in ("r", "R", "BackSpace"):
            self.reset()
        elif self.mode == "Joint":
            if k == "Left":
                self.q1 += DQ
            elif k == "Right":
                self.q1 -= DQ
            elif k == "Up":
                self.q2 += DQ
            elif k == "Down":
                self.q2 -= DQ
        else:  # Cartesian
            x, y, _ = forward_kinematics(self.q1, self.q2)
            if k == "Left":
                x -= DX
            elif k == "Right":
                x += DX
            elif k == "Up":
                y += DX
            elif k == "Down":
                y -= DX
            else:
                self.draw()
                return
            sol = inverse_kinematics(x, y, self.elbow_up)
            if sol:
                self.q1, self.q2 = sol
            else:
                self.msg = "Target unreachable!"
        self.draw()

    def px(self, x, y):
        return self.SIZE / 2 + x * self.SCALE, self.SIZE / 2 - y * self.SCALE

    def draw(self):
        c = self.canvas
        c.delete("all")
        r = L1 + L2
        c.create_oval(*self.px(-r, r), *self.px(r, -r), outline="#ccc", dash=(4, 4))
        c.create_line(*self.px(-r, 0), *self.px(r, 0), fill="#ddd")
        c.create_line(*self.px(0, -r), *self.px(0, r), fill="#ddd")
        ex, ey = L1 * math.cos(self.q1), L1 * math.sin(self.q1)
        x, y, th = forward_kinematics(self.q1, self.q2)
        c.create_line(*self.px(0, 0), *self.px(ex, ey), *self.px(x, y),
                      width=6, fill="#1f4e79", capstyle="round", joinstyle="round")
        for p in [(0, 0), (ex, ey)]:
            a, b = self.px(*p)
            c.create_oval(a - 6, b - 6, a + 6, b + 6, fill="black")
        a, b = self.px(x, y)
        c.create_oval(a - 6, b - 6, a + 6, b + 6, fill="#e74c3c")
        self.info.config(text=(
            f"Mode: {self.mode}   Elbow: {'up' if self.elbow_up else 'down'}   {self.msg}\n"
            f"q1 = {math.degrees(self.q1):7.2f} deg   q2 = {math.degrees(self.q2):7.2f} deg\n"
            f"x  = {x:7.3f} m     y  = {y:7.3f} m     theta = {math.degrees(th):7.2f} deg\n"
            "M/Space: mode | E/Enter: elbow | R/Backspace: reset | arrows: move"))


if __name__ == "__main__":
    # Self-test: IK(FK(q)) must return the same pose
    for q1, q2 in [(0.5, 1.0), (1.2, -0.7), (-0.3, 0.4)]:
        x, y, _ = forward_kinematics(q1, q2)
        s = inverse_kinematics(x, y, elbow_up=q2 >= 0)
        assert s and abs(s[0] - q1) < 1e-9 and abs(s[1] - q2) < 1e-9
    print("Kinematics self-test passed")
    root = tk.Tk()
    App(root)
    root.mainloop()
