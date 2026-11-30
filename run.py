"""本地开发入口：python run.py"""
from rtu_lab.app import create_app

if __name__ == "__main__":
    app = create_app()
    app.run(host="0.0.0.0", port=8000, debug=False)
