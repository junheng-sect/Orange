"""两套页面共用构建依赖，每次只生成请求的入口。"""
from pathlib import Path
import subprocess


def bundle(entry):
    tools = Path(__file__).resolve().parents[1]
    # 从同一目录解析所有 three 导入，避免旧版应用各自的 node_modules 混入。
    subprocess.run(["./node_modules/.bin/esbuild", str(entry.relative_to(tools)),
                    "--alias:three=three", "--bundle", "--format=iife", "--minify",
                    "--target=es2020", "--supported:template-literal=false",
                    f"--outfile={entry.parent.name}/web/{entry.name}"], check=True, cwd=tools)
