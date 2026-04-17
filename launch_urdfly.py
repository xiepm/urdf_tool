import sys
import traceback
from pathlib import Path


APP_ROOT = Path(__file__).resolve().parent
LOG_FILE = APP_ROOT / "URDFly-launch.log"


def write_log(text):
    with LOG_FILE.open("a", encoding="utf-8") as file:
        file.write(text)
        if not text.endswith("\n"):
            file.write("\n")


def show_fatal_message(message):
    try:
        import tkinter as tk
        from tkinter import messagebox

        root = tk.Tk()
        root.withdraw()
        messagebox.showerror("URDFly Startup Error", message)
        root.destroy()
        return
    except Exception:
        pass

    print(message, file=sys.stderr)
    input("Press Enter to exit...")


def main():
    try:
        import main as urdfly_main
    except Exception:
        error_text = traceback.format_exc()
        write_log(error_text)
        show_fatal_message(
            "URDFly failed to start.\n\n"
            f"A detailed log was written to:\n{LOG_FILE}\n\n"
            "Error summary:\n"
            f"{error_text[-1500:]}"
        )
        return 1

    try:
        return urdfly_main.main()
    except Exception:
        error_text = traceback.format_exc()
        write_log(error_text)
        show_fatal_message(
            "URDFly crashed after startup.\n\n"
            f"A detailed log was written to:\n{LOG_FILE}\n\n"
            "Error summary:\n"
            f"{error_text[-1500:]}"
        )
        return 1


if __name__ == "__main__":
    sys.exit(main())
