import requests

# 设置 FastAPI 服务的 URL
url = "http://127.0.0.1:9020/api/v1/realman/start-movement/"

# 发送 POST 请求
response = requests.post(url)

# 打印响应结果
if response.status_code == 200:
    print("请求成功，机械臂开始运动")
else:
    print(f"请求失败，状态码：{response.status_code}, 错误信息：{response.text}")

