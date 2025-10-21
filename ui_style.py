# Simple ttk styles for dark UI with good contrast

def apply_style(style):
    try:
        style.theme_use("clam")
    except Exception:
        pass

    style.configure(
        "TButton",
        padding=8,
        font=("Inter", 10),
        foreground="#ffffff",
        background="#1f2937",
        borderwidth=0,
        relief="flat",
    )
    style.map(
        "TButton",
        foreground=[("disabled", "#94a3b8"), ("active", "#ffffff"), ("pressed", "#ffffff")],
        background=[("disabled", "#1f2937"), ("active", "#334155"), ("pressed", "#0ea5b8")],
    )
    style.configure(
        "Accent.TButton",
        padding=8,
        font=("Inter", 10, "bold"),
        foreground="#0b1220",
        background="#22d3ee",
        borderwidth=0,
    )
    style.map(
        "Accent.TButton",
        foreground=[("disabled", "#0b1220"), ("active", "#0b1220")],
        background=[("disabled", "#38bdf8"), ("active", "#06b6d4"), ("pressed", "#0891b2")],
    )
