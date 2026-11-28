import urllib.request
import re

try:
    content = urllib.request.urlopen("http://127.0.0.1:4747/", timeout=3).read().decode("utf-8", errors="ignore")
    print("--- DroidCam Web Server HTML ---")
    urls = re.findall(r'(?:src|href)=["\']([^"\']+)["\']', content)
    for u in urls:
        print("URL found:", u)
    
    # Also print any script text or endpoint references
    for line in content.splitlines():
        if any(keyword in line.lower() for keyword in ["video", "cam", "mjpeg", "feed", "stream", "jpg"]):
            print("LINE:", line.strip())
except Exception as e:
    print("Error:", e)
