import tkinter as tk
import math

class RoboticArmSimulator:
    def __init__(self, root, width=800, height=600):
        self.root = root
        self.root.title("2-Axis 2D Robotic Arm Simulator")
        
        self.width = width
        self.height = height
        self.canvas = tk.Canvas(root, width=width, height=height, bg="white")
        self.canvas.pack()

        # Arm parameters
        self.origin_x = width // 2
        self.origin_y = height // 2
        self.l1 = 150  # Length of first segment
        self.l2 = 120  # Length of second segment
        
        # Initial angles (in radians)
        self.theta1 = 0.0
        self.theta2 = 0.0

        # Bind mouse movement
        self.canvas.bind("<Motion>", self.on_mouse_move)
        
        # Initial draw
        self.draw_arm()

    def on_mouse_move(self, event):
        target_x = event.x
        target_y = event.y
        self.solve_inverse_kinematics(target_x, target_y)
        self.draw_arm()

    def solve_inverse_kinematics(self, target_x, target_y):
        # Translate target to origin-relative coordinates
        dx = target_x - self.origin_x
        dy = self.origin_y - target_y  # Y-axis is inverted in screen coords

        dist = math.sqrt(dx*dx + dy*dy)

        # Reachability check: Limit distance to total arm length
        if dist > (self.l1 + self.l2):
            scale = (self.l1 + self.l2) / dist
            dx *= scale
            dy *= scale
            dist = self.l1 + self.l2
        
        # Law of Cosines to find the elbow angle (theta2)
        # c^2 = a^2 + b^2 - 2ab*cos(C)
        # dist^2 = l1^2 + l2^2 - 2*l1*l2*cos(180 - theta2_internal)
        # cos(angle_at_elbow) = (l1^2 + l2^2 - dist^2) / (2 * l1 * l2)
        
        # Clamp value for acos domain [-1, 1] due to float precision
        cos_angle_elbow = (self.l1**2 + self.l2**2 - dist**2) / (2 * self.l1 * self.l2)
        cos_angle_elbow = max(-1.0, min(1.0, cos_angle_elbow))
        
        # Internal angle at elbow
        alpha = math.acos(cos_angle_elbow)
        
        # theta2 is deviation from straight line of l1
        # If we define theta2=0 as straight, then the angle is (pi - alpha)
        # Typically for standard conventions:
        self.theta2 = math.pi - alpha

        # Law of Sines or geometric projection for shoulder angle (theta1)
        # theta1 = atan2(dy, dx) - angle_offset
        # angle_offset is the angle inside the triangle at the shoulder
        
        # cos(angle_offset) = (l1^2 + dist^2 - l2^2) / (2 * l1 * dist)
        cos_angle_shoulder = (self.l1**2 + dist**2 - self.l2**2) / (2 * self.l1 * dist)
        cos_angle_shoulder = max(-1.0, min(1.0, cos_angle_shoulder))
        beta = math.acos(cos_angle_shoulder)

        base_angle = math.atan2(dy, dx)
        self.theta1 = base_angle - beta
        
        # Alternative solution (elbow down vs elbow up) can be implemented here
        # For this sim, we stick to one configuration.

    def draw_arm(self):
        self.canvas.delete("all")

        # Forward Kinematics to find joint positions
        # Joint 1 (Base)
        j1_x = self.origin_x
        j1_y = self.origin_y

        # Joint 2 (Elbow)
        # Note: Screen Y is inverted, so we subtract dy
        j2_x = j1_x + self.l1 * math.cos(self.theta1)
        j2_y = j1_y - self.l1 * math.sin(self.theta1)

        # End Effector
        # Theta2 is relative to link 1
        total_angle = self.theta1 + self.theta2
        j3_x = j2_x + self.l2 * math.cos(total_angle)
        j3_y = j2_y - self.l2 * math.sin(total_angle)

        # Draw Base
        self.canvas.create_oval(j1_x-10, j1_y-10, j1_x+10, j1_y+10, fill="gray")

        # Draw Link 1
        self.canvas.create_line(j1_x, j1_y, j2_x, j2_y, width=6, fill="blue")

        # Draw Elbow
        self.canvas.create_oval(j2_x-8, j2_y-8, j2_x+8, j2_y+8, fill="gray")

        # Draw Link 2
        self.canvas.create_line(j2_x, j2_y, j3_x, j3_y, width=6, fill="red")

        # Draw End Effector
        self.canvas.create_oval(j3_x-5, j3_y-5, j3_x+5, j3_y+5, fill="green")
        
        # Draw Debug Info
        info_text = f"Theta1: {math.degrees(self.theta1):.2f}°\nTheta2: {math.degrees(self.theta2):.2f}°"
        self.canvas.create_text(10, 10, anchor="nw", text=info_text, font=("Arial", 12))

if __name__ == "__main__":
    root = tk.Tk()
    app = RoboticArmSimulator(root)
    root.mainloop()
