import time
import tkinter as tk

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String


class ColorPicker(Node):
    def __init__(self, root: tk.Tk):
        super().__init__("color_picker")

        self._selected_color = "none"

        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.color_selected_publisher = self.create_publisher(
            String, "/color_picker/instruction", ready_qos
        )

        self._arm_ready = False
        self._arm_holding = False
        self._drop_requested = False

        self.root = root
        self.root.title("Color Selector")
        self.root.geometry("420x350")

        # Main UI panel container
        panel = tk.Frame(root, padx=20, pady=20, bg="#1e1e1e")
        panel.pack(fill=tk.BOTH, expand=True)

        # Status display
        self.status_var = tk.StringVar()
        status_label = tk.Label(
            panel,
            textvariable=self.status_var,
            fg="white",
            bg="#1e1e1e",
            font=("Arial", 20, "bold"),
        )
        status_label.pack(pady=(0, 16))

        # Button row frame inside the panel
        btn_frame = tk.Frame(panel, bg="#1e1e1e")
        btn_frame.pack(fill=tk.BOTH, expand=True)

        # Make both columns and rows expand evenly when resized
        btn_frame.columnconfigure(0, weight=1)
        btn_frame.columnconfigure(1, weight=1)
        btn_frame.rowconfigure(0, weight=1)
        btn_frame.rowconfigure(1, weight=1)

        colors = [
            ("Red", "#d9534f", "#e4726f"),
            ("Green", "#5cb85c", "#74c674"),
            ("Blue", "#0275d8", "#1a8ef3"),
            ("Yellow", "#f0ad4e", "#f4be72"),
        ]

        # Store button references so they can be modified later
        self.buttons: dict[str, tk.Button] = {}

        for index, (name, hex_color, hover_color) in enumerate(colors):
            row = index // 2  # 0 for first two, 1 for next two
            col = index % 2  # 0 for left column, 1 for right column
            text_color = "black" if name == "Yellow" else "white"
            btn = tk.Button(
                btn_frame,
                text=name,
                bg=hex_color,
                fg=text_color,
                activebackground=hover_color,  # Hover & click background color
                activeforeground=text_color,  # Hover & click text color
                disabledforeground="#555555",  # Optional: custom disabled text color
                font=("Arial", 14, "bold"),
                width=10,
                height=2,
                command=lambda c=name: self.on_select_color(c),
            )
            # sticky="nsew" stretches the button to fill its grid cell cleanly
            btn.grid(row=row, column=col, padx=8, pady=8, sticky="nsew")
            self.buttons[name] = btn

        self.drop_button = tk.Button(
            btn_frame,
            text="Drop",
            bg="#999999",
            fg="#000000",
            activebackground="#cccccc",  # Hover & click background color
            activeforeground="#000000",  # Hover & click text color
            disabledforeground="#555555",  # Optional: custom disabled text color
            font=("Arial", 14, "bold"),
            width=10,
            height=2,
            command=lambda c="name": self.on_select_drop(),
        )
        self.drop_button.grid(
            row=2, column=0, columnspan=2, sticky="ew", padx=5, pady=(12, 5)
        )

        self.arm_ready_react(False)

        msg = Bool()
        msg.data = False
        self.arm_holding_callback(msg)

        self.root.after(20, self.ros_loop)

    def arm_ready_callback(self, msg: Bool):
        if msg.data != self._arm_ready:
            self.arm_ready_react(msg.data)

        if not self._arm_holding:
            self._drop_requested = False

        can_drop = self._arm_holding and not self._drop_requested

        self.drop_button.config(state=tk.NORMAL if can_drop else tk.DISABLED)

    def arm_holding_callback(self, msg: Bool):
        self._arm_holding = msg.data
        self.drop_button.config(state=tk.NORMAL if self._arm_holding else tk.DISABLED)

    def arm_ready_react(self, ready: bool):
        if not ready:
            self.status_var.set("Waiting for arm")
        else:
            self.status_var.set("Selected: None")

        self._selected_color = "none"
        self._arm_ready = ready

        for btn in self.buttons.values():
            btn.config(state=tk.NORMAL if ready else tk.DISABLED)

        self.update_button_selection()
        self.publish_color()

    def on_select_color(self, color_name: str):
        if not self._arm_ready:
            return

        self.status_var.set(f"Selected: {color_name}")
        self._selected_color = color_name.lower()

        self.update_button_selection()
        self.publish_color()

    def publish_color(self):
        msg = String()
        msg.data = self._selected_color

        self.color_selected_publisher.publish(msg)

    def publish_drop(self):
        msg = String()
        msg.data = "drop"

        self.color_selected_publisher.publish(msg)

    def update_button_selection(self):
        for name, btn in self.buttons.items():
            selected = name.lower() == self._selected_color

            btn.config(
                relief=tk.SUNKEN if selected else tk.RAISED,
                borderwidth=5 if selected else 2,
                text=f"✓ {name}" if selected else name,
            )

    def on_select_drop(self):
        if not self._arm_holding or self._drop_requested:
            return

        self._drop_requested = True
        self.drop_button.config(state=tk.DISABLED)
        self.status_var.set("Drop requested")

        self.publish_drop()

    def ros_loop(self):
        if not rclpy.ok():
            self.root.quit()
            return

        rclpy.spin_once(self, timeout_sec=0.0)
        self.root.after(20, self.ros_loop)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    root = tk.Tk()
    node = ColorPicker(root)

    try:
        root.mainloop()

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            if rclpy.ok():
                node.get_logger().info("Clearing color selection before shutdown")

                node._selected_color = "none"

                # Send several stop commands before destroying the node
                for _ in range(5):
                    node.publish_color()
                    time.sleep(0.1)

            node.destroy_node()
        rclpy.try_shutdown()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
