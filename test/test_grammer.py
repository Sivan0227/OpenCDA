


import cv2
import numpy as np
from ctypes import windll
import win32gui, win32print,win32api,win32con
import win32ui
import pyautogui

 
 
def capture_win_alt(hwnd=None, bmpFileName='hwnd.bmp', jpgFileName='hwnd.png', delete=False,
                    program_windowTitle='Swapface', program_className='Chrome_WidgetWin_1'):
    # Adapted from https://stackoverflow.com/questions/19695214/screenshot-of-inactive-window-printwindow-win32gui
    windll.user32.SetProcessDPIAware()
    if not hwnd:
        hwnd = win32gui.FindWindow(None, program_windowTitle)
        # hwnd = win32gui.FindWindowEx(0, 0, program_className, program_windowTitle)q
    if not hwnd:
        return None
    # print(win32gui.GetClientRect(hwnd))
    left, top, right, bottom = win32gui.GetClientRect(hwnd)
    w = right - left
    h = bottom - top
    hwnd_dc = win32gui.GetWindowDC(hwnd)
    mfc_dc = win32ui.CreateDCFromHandle(hwnd_dc)
    save_dc = mfc_dc.CreateCompatibleDC()
    bitmap = win32ui.CreateBitmap()
    bitmap.CreateCompatibleBitmap(mfc_dc, w, h)
    save_dc.SelectObject(bitmap)
    print(hwnd)
    # If Special K is running, this number is 3. If not, 1
    result = windll.user32.PrintWindow(hwnd, save_dc.GetSafeHdc(), 3)
    bmpinfo = bitmap.GetInfo()
    bmpstr = bitmap.GetBitmapBits(True)
    img = np.frombuffer(bmpstr, dtype=np.uint8).reshape((bmpinfo["bmHeight"], bmpinfo["bmWidth"], 4))
    img = np.ascontiguousarray(img)[..., :-1]  # make image C_CONTIGUOUS and drop alpha channel
    if not result:  # result should be 1
        win32gui.DeleteObject(bitmap.GetHandle())
        save_dc.DeleteDC()
        mfc_dc.DeleteDC()
        win32gui.ReleaseDC(hwnd, hwnd_dc)
        raise RuntimeError(f"Unable to acquire screenshot! Result: {result}")
    cv2.imwrite(jpgFileName, img[:900,760:840])
    return img
 
 
def main(jpgFileName):
    pyautogui.FAILSAFE = False
    WINDOW_NAME = "CarlaUE4  "
    # while cv2.waitKey(1) != ord('q'):
    screenshot = capture_win_alt(program_windowTitle=WINDOW_NAME,jpgFileName=jpgFileName)
    print(screenshot.shape)
    # cv2.imwrite(screenshot,'')
    # cv2.imshow('demo', screenshot)
    # cv2.waitKey()
    # if screenshot is not None:
    #     print(screenshot.shape)


def window_capture():
    hwnd = win32gui.FindWindow(None, "CarlaUE4  ")
    # hwnd = 0 # 窗口的编号，0号表示当前活跃窗口
    # 根据窗口句柄获取窗口的设备上下文DC（Divice Context）
    hwndDC = win32gui.GetWindowDC(hwnd)
    # 根据窗口的DC获取mfcDC
    mfcDC = win32ui.CreateDCFromHandle(hwndDC)
    # mfcDC创建可兼容的DC
    saveDC = mfcDC.CreateCompatibleDC()
    # 创建bigmap准备保存图片
    saveBitMap = win32ui.CreateBitmap()
    # 获取监控器信息
    MoniterDev = win32api.EnumDisplayMonitors(None, None)
    w,h=get_real_resolution()
    # print w,h　　　#图片大小
    # 为bitmap开辟空间
    saveBitMap.CreateCompatibleBitmap(mfcDC, w, h)
    # 高度saveDC，将截图保存到saveBitmap中
    saveDC.SelectObject(saveBitMap)
    # 截取从左上角（0，0）长宽为（w，h）的图片
    saveDC.BitBlt((0, 0), (w, h), mfcDC, (0, 0), win32con.SRCCOPY)
    try:
        saveBitMap.SaveBitmapFile(saveDC,"tempcap.bmp")
    except Exception as e:
        print("错误")
        pass
    win32gui.DeleteObject(saveBitMap.GetHandle())
    saveDC.DeleteDC()
    mfcDC.DeleteDC()
    win32gui.ReleaseDC(win32gui.GetDesktopWindow(), hwndDC)
def get_real_resolution():
    """获取真实的分辨率"""
    hDC = win32gui.GetDC(0)
    # 横向分辨率
    w = win32print.GetDeviceCaps(hDC, win32con.DESKTOPHORZRES)
    # 纵向分辨率
    h = win32print.GetDeviceCaps(hDC, win32con.DESKTOPVERTRES)
    proportion = round(w/h, 2)
    return w, h

if __name__ == '__main__':
    main('hwnd.png')
    # front_veh_speed_candidate = [ i for i in range (0,85,10)]
    # TTC_candidate = list(map(float, np.arange(1.5,5.5,0.5)))
    # flow1_candidate = [i for i in range (200,2200,400)]
    # flow2_candidate = [i for i in range (200,2200,400)]
    # platoon_length_candidate = [i for i in range (3,7,1)]
    # cftb_acc_candidate = list(map(float, np.arange(2,9.5,0.5)))
    # lane_change_time_candidate = [i for i in range (1,4,1)]
    # training_data_label = []
    # for flow2 in flow2_candidate:
    #     for flow1 in flow1_candidate:
    #         for vc in front_veh_speed_candidate:
    #             for ttc in TTC_candidate:         
    #                 for pl in platoon_length_candidate:
    #                     for cftb in cftb_acc_candidate:
    #                         for lct in lane_change_time_candidate:
    #                             training_data_label.append(tuple([vc,ttc,cftb,flow1,flow2,pl,lct]))
    # import numpy as np
    # x = np.arange(10,20,0.2)
    # print (x.type)
#     a  = FSM.SINGLE
#     print(a.name)
#     b = (1,2,3)
#     print(str(b)[1:-1])
