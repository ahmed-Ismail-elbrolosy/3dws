import os
import tkinter as tk
from tkinter import filedialog, messagebox
from PIL import Image, ImageOps, ImageTk


class JpgBrowserApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("JPG Browser")
        self.root.geometry("1100x760")
        self.root.minsize(700, 500)

        self.folder_path = ""
        self.image_paths: list[str] = []
        self.current_index = 0
        self.current_photo: ImageTk.PhotoImage | None = None

        self._build_ui()
        self._bind_keys()

    def _build_ui(self) -> None:
        top_bar = tk.Frame(self.root)
        top_bar.pack(fill=tk.X, padx=10, pady=(10, 6))

        self.select_btn = tk.Button(top_bar, text="Select Folder", command=self.select_folder)
        self.select_btn.pack(side=tk.LEFT)

        self.folder_label = tk.Label(top_bar, text="No folder selected", anchor="w")
        self.folder_label.pack(side=tk.LEFT, padx=(10, 0), fill=tk.X, expand=True)

        self.counter_label = tk.Label(top_bar, text="0/0", width=10, anchor="e")
        self.counter_label.pack(side=tk.RIGHT)

        image_container = tk.Frame(self.root, bd=1, relief=tk.SUNKEN)
        image_container.pack(fill=tk.BOTH, expand=True, padx=10, pady=6)

        self.image_label = tk.Label(image_container, text="Select a folder with .jpg images")
        self.image_label.pack(fill=tk.BOTH, expand=True)
        self.image_label.bind("<Configure>", lambda _e: self.show_current_image())

        bottom_bar = tk.Frame(self.root)
        bottom_bar.pack(fill=tk.X, padx=10, pady=(6, 10))

        self.prev_btn = tk.Button(bottom_bar, text="◀ Previous", width=12, command=self.prev_image, state=tk.DISABLED)
        self.prev_btn.pack(side=tk.LEFT)

        self.next_btn = tk.Button(bottom_bar, text="Next ▶", width=12, command=self.next_image, state=tk.DISABLED)
        self.next_btn.pack(side=tk.LEFT, padx=6)

        self.delete_btn = tk.Button(bottom_bar, text="Delete This Pic", width=14, command=self.delete_current_image, state=tk.DISABLED)
        self.delete_btn.pack(side=tk.LEFT, padx=(10, 0))

        self.name_label = tk.Label(bottom_bar, text="", anchor="w")
        self.name_label.pack(side=tk.LEFT, padx=(14, 0), fill=tk.X, expand=True)

    def _bind_keys(self) -> None:
        self.root.bind("<Left>", lambda _e: self.prev_image())
        self.root.bind("<Right>", lambda _e: self.next_image())
        self.root.bind("<q>", lambda _e: self.delete_current_image())
        self.root.bind("<Q>", lambda _e: self.delete_current_image())

    def select_folder(self) -> None:
        selected = filedialog.askdirectory(title="Select image folder")
        if not selected:
            return

        self.folder_path = selected
        self.folder_label.config(text=selected)
        self.load_images()

    def load_images(self) -> None:
        if not self.folder_path:
            return

        files = sorted(os.listdir(self.folder_path), key=lambda name: name.lower())
        self.image_paths = [
            os.path.join(self.folder_path, filename)
            for filename in files
            if filename.lower().endswith(".jpg")
        ]
        self.image_paths = [
            os.path.join(self.folder_path, filename)
            for filename in files
            if filename.lower().endswith(".png")
        ]

        self.current_index = 0
        self.show_current_image()

    def show_current_image(self) -> None:
        total = len(self.image_paths)
        self.counter_label.config(text=f"{self.current_index + 1 if total else 0}/{total}")

        has_images = total > 0
        self.prev_btn.config(state=tk.NORMAL if has_images and self.current_index > 0 else tk.DISABLED)
        self.next_btn.config(state=tk.NORMAL if has_images and self.current_index < total - 1 else tk.DISABLED)
        self.delete_btn.config(state=tk.NORMAL if has_images else tk.DISABLED)

        if not has_images:
            self.image_label.config(image="", text="No .jpg images in this folder")
            self.name_label.config(text="")
            self.current_photo = None
            return

        image_path = self.image_paths[self.current_index]
        self.name_label.config(text=os.path.basename(image_path))

        try:
            image = Image.open(image_path)
            image = ImageOps.exif_transpose(image)

            area_w = max(self.image_label.winfo_width(), 100)
            area_h = max(self.image_label.winfo_height(), 100)

            image.thumbnail((area_w - 12, area_h - 12), Image.Resampling.LANCZOS)
            self.current_photo = ImageTk.PhotoImage(image)

            self.image_label.config(image=self.current_photo, text="")
        except Exception as error:
            self.image_label.config(image="", text=f"Could not open image:\n{error}")
            self.current_photo = None

    def prev_image(self) -> None:
        if not self.image_paths:
            return
        if self.current_index > 0:
            self.current_index -= 1
            self.show_current_image()

    def next_image(self) -> None:
        if not self.image_paths:
            return
        if self.current_index < len(self.image_paths) - 1:
            self.current_index += 1
            self.show_current_image()

    def delete_current_image(self) -> None:
        if not self.image_paths:
            return

        image_path = self.image_paths[self.current_index]

        try:
            os.remove(image_path)
        except Exception as error:
            messagebox.showerror("Delete failed", f"Could not delete file:\n{error}")
            return

        del self.image_paths[self.current_index]
        if self.current_index >= len(self.image_paths):
            self.current_index = max(0, len(self.image_paths) - 1)

        self.show_current_image()


def main() -> None:
    root = tk.Tk()
    app = JpgBrowserApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
