import win32gui

def enum_window_handles_and_titles():
    def callback(hwnd, handles_and_titles):
        if win32gui.IsWindowVisible(hwnd):
            title = win32gui.GetWindowText(hwnd)
            handles_and_titles.append((hwnd, title))
    
    handles_and_titles = []
    win32gui.EnumWindows(callback, handles_and_titles)
    return handles_and_titles

if __name__ == "__main__":
    window_handles_and_titles = enum_window_handles_and_titles()
    for hwnd, title in window_handles_and_titles:
        print(f"Window Handle: {hwnd}, Title: ‘{title}’")
