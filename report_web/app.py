# -*- coding: utf-8 -*-
"""
CW32L010 智能 PWM 电机控制器 —— 技术报告 Web 展示页
Flask 本地服务：运行后浏览器访问 http://127.0.0.1:5000
"""
from flask import Flask, render_template

app = Flask(__name__)


@app.route('/')
def index():
    return render_template('report.html')


if __name__ == '__main__':
    # host=127.0.0.1 仅本机访问；如需局域网访问改为 0.0.0.0
    app.run(host='127.0.0.1', port=5000, debug=True)
