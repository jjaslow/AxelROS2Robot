import time
import tkinter as tk

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from my_interfaces.msg import ArmState


class ColorPicker(Node):
    def __init__(self, root: tk.Tk):
        super().__init__("color_picker")

        self.setup_ui(root)

        ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.color_picker_instruction_publisher = self.create_publisher(
            String, "/color_picker/instruction", ready_qos
        )

        self.drop_instruction_publisher = self.create_publisher(
            String, "/arm_instruction", 10
        )

        self.arm_state_subscription = self.create_subscription(
            ArmState,
            "/arm_controller/state",
            self.arm_state_callback,
            ready_qos,
        )

        self._selected_color = "none"
        self._arm_state = None
        self.arm_state_callback(ArmState(state=ArmState.UNKNOWN))
        self.publish_color_selection(String(data="none"))

        self.root.after(20, self.ros_loop)

    def arm_state_callback(self, msg: ArmState):
        if msg.state == self._arm_state:
            return

        self._arm_state = msg.state

        self.disable_all_buttons()

        if msg.state == ArmState.UNKNOWN:
            self.mode_label.set("Loading...")
        elif msg.state == ArmState.INITIALIZING:
            self.mode_label.set("Initializing Robot...")
            self._selected_color = "none"
            self.publish_color_selection(String(data=self._selected_color))
            self.update_color_button_selection()
        elif msg.state == ArmState.MOVING_TO_VIEWING_POSITION:
            self.mode_label.set("Moving to viewing position...")
            self._selected_color = "none"
            self.publish_color_selection(String(data=self._selected_color))
            self.update_color_button_selection()
        elif msg.state == ArmState.IN_VIEWING_POSITION:
            self.mode_label.set("Selected: None")
            self._selected_color = "none"
            self.update_color_button_selection()
            self.enable_color_buttons()
        elif msg.state == ArmState.GRABBING_BLOCK:
            self.mode_label.set(f"Grabbing {self._selected_color} block.")
            self.publish_color_selection(String(data="none"))
        elif msg.state == ArmState.HOLDING_BLOCK:
            self.mode_label.set(f"Holding {self._selected_color} block.")
            self.enable_drop_button()
        elif msg.state == ArmState.DROPPING_BLOCK:
            self.mode_label.set(f"Dropping {self._selected_color} block.")
            self._selected_color = "none"
        elif msg.state == ArmState.ERROR:
            self.mode_label.set("ERROR")
            self._selected_color = "none"
            self.publish_color_selection(String(data=self._selected_color))

    def disable_all_buttons(self):
        for btn in self.color_buttons.values():
            btn.config(state=tk.DISABLED)
        self.drop_button.config(state=tk.DISABLED)

    def enable_color_buttons(self):
        for btn in self.color_buttons.values():
            btn.config(state=tk.NORMAL)

    def enable_drop_button(self):
        self.drop_button.config(state=tk.NORMAL)

    def on_select_drop(self):
        self.update_color_button_selection()
        self.drop_instruction_publisher.publish(String(data="drop"))

    def on_select_color(self, color_name: str):
        self._selected_color = color_name.lower()
        self.mode_label.set(f"Selected: {self._selected_color} block.")

        self.update_color_button_selection()
        self.publish_color_selection(String(data=self._selected_color))

    def publish_color_selection(self, selection: String):
        self.color_picker_instruction_publisher.publish(selection)

    def update_color_button_selection(self):
        for name, btn in self.color_buttons.items():
            selected = name.lower() == self._selected_color

            btn.config(
                relief=tk.SUNKEN if selected else tk.RAISED,
                borderwidth=5 if selected else 2,
                text=f"✓ {name}" if selected else name,
            )

    def ros_loop(self):
        if not rclpy.ok():
            self.root.quit()
            return

        rclpy.spin_once(self, timeout_sec=0.0)
        self.root.after(20, self.ros_loop)

    def setup_ui(self, root: tk.Tk):
        self.root = root
        self.root.title("Color Selector")
        self.root.geometry("420x350")

        # Main UI panel container
        panel = tk.Frame(root, padx=20, pady=20, bg="#1e1e1e")
        panel.pack(fill=tk.BOTH, expand=True)

        # Status display
        self.mode_label = tk.StringVar()
        status_label = tk.Label(
            panel,
            textvariable=self.mode_label,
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
        self.color_buttons: dict[str, tk.Button] = {}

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
            self.color_buttons[name] = btn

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
                    node.publish_color_selection(String(data=node._selected_color))
                    time.sleep(0.1)

            node.destroy_node()
        rclpy.try_shutdown()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
