"""Render an evidence video from real pipeline artifacts, without new inference.

Prompts come from saved requests; scores, verdicts and motion come from reports.
Candidate poses are displayed in the original base frame. They are proposals,
not robot motion. The PyBullet MP4 is copied frame by frame at its original rate.
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import textwrap
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from pipeline.common.ply import read_ply
from pipeline.common.report import StageError, StageReport, file_sha256, stage_run, write_json
from pipeline.graspgen.preview import gripper_lines

SIZE = (1280, 720)
FPS = 10
BG, FG, MUTED = '#101b2b', '#edf4fc', '#aec0d7'
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
MONO = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'


def font(size=22, mono=False):
    return ImageFont.truetype(MONO if mono else FONT, size)


def board(title, subtitle=''):
    image = Image.new('RGB', SIZE, BG)
    draw = ImageDraw.Draw(image)
    draw.text((32, 20), title, fill=FG, font=font(30))
    draw.text((32, 64), subtitle, fill=MUTED, font=font(18))
    draw.line((32, 98, 1248, 98), fill='#35516c', width=2)
    draw.text((32, 684), 'PIPELINE REAL / clip RGB-D  |  PyBullet: geometria approssimata, presa ideale',
              fill=MUTED, font=font(17))
    return image


def wrapped(draw, text, xy, width=54, size=22, color=FG):
    x, y = xy
    for para in str(text).splitlines():
        for line in textwrap.wrap(para, width=width, break_long_words=True) or ['']:
            draw.text((x, y), line, fill=color, font=font(size))
            y += size + 7
    return y


def paste_fit(image, source, box):
    tile = ImageOps.contain(source.convert('RGB'), (box[2]-box[0], box[3]-box[1]))
    image.paste(tile, (box[0] + (box[2]-box[0]-tile.width)//2,
                       box[1] + (box[3]-box[1]-tile.height)//2))


class Writer:
    def __init__(self, path):
        self.frames = 0
        self.chapters = []
        self.log = path.with_suffix('.ffmpeg.log').open('wb')
        self.process = subprocess.Popen([
            'ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', '1280x720', '-r', str(FPS), '-i', '-', '-an', '-c:v', 'libx264',
            '-preset', 'fast', '-threads', '2', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=self.log)

    def chapter(self, title):
        self.chapters.append({'title': title, 'start_s': self.frames / FPS})

    def frame(self, image, seconds=None):
        data = image.convert('RGB').tobytes()
        for _ in range(max(1, round(seconds * FPS)) if seconds else 1):
            self.process.stdin.write(data)
            self.frames += 1

    def close(self):
        self.process.stdin.close()
        code = self.process.wait()
        self.log.close()
        if code:
            raise RuntimeError('Evidence video encoding failed; inspect ffmpeg log')


def prompt_pages(writer, title, request_path):
    request = json.loads(request_path.read_text())
    for message in request['messages']:
        content = message['content']
        lines = []
        for raw in content.splitlines():
            lines.extend(textwrap.wrap(raw, width=102, replace_whitespace=False, drop_whitespace=False) or [''])
        chunks = [lines[i:i+19] for i in range(0, len(lines), 19)]
        for i, chunk in enumerate(chunks):
            image = board(title, f"{request['model']} / {message['role']} / pagina {i+1} di {len(chunks)} / richiesta salvata")
            draw = ImageDraw.Draw(image)
            for row, line in enumerate(chunk):
                draw.text((32, 116 + 27*row), line, fill=FG, font=font(19, True))
            writer.frame(image, 3.5)


def candidate_projection(points, candidates):
    # Fixed orthographic projection, common metric scale for every proposal.
    eye = np.array([1., -1.4, 1.1]); eye /= np.linalg.norm(eye)
    right = np.cross([0, 0, 1], eye); right /= np.linalg.norm(right)
    up = np.cross(eye, right)
    basis = np.stack([right, up], axis=1)
    projected = np.concatenate([points @ basis] + [gripper_lines(c['T_base_gripper']) @ basis for c in candidates])
    lo, hi = projected.min(axis=0), projected.max(axis=0)
    center = (lo + hi) / 2
    scale = min(720/max(hi[0]-lo[0], .01), 440/max(hi[1]-lo[1], .01))

    def project(xyz):
        uv = (np.asarray(xyz) @ basis - center) * scale
        return np.column_stack([420 + uv[:, 0], 380 - uv[:, 1]])
    return project


def render(run_dir, output=None):
    run = Path(run_dir).resolve()
    plan = StageReport.load(run / 'plan.json', expect_stage='plan')
    capture = StageReport.load(run / 'real_capture.json', expect_stage='real_capture')
    segment = StageReport.load(run / 'real_segmentation.json', expect_stage='real_segmentation')
    review = StageReport.load(run / 'real_refinement.json', expect_stage='real_refinement')
    preview = StageReport.load(run / 'real_simulation_preview.json', expect_stage='real_simulation_preview')
    source_files = [run/'plan.json', run/'real_capture.json', run/'real_segmentation.json',
                    run/'real_refinement.json', run/'real_deprojection.json', run/'real_simulation_preview.json']
    for report in (plan, capture, segment, review):
        source_files.extend(Path(p) for p in report.artifacts.values())
    source_files.extend(Path(capture.data['clip'][key]) for key in ('color', 'depth', 'camera_yaml'))
    # Fail before opening the output if any required evidence is missing.
    for name in ('plan_prompt.json', 'real_refine_prompt_01.json', 'real_refine_prompt_02.json'):
        source_files.append(run/name)
    batches = []
    for attempt in preview.data['attempts']:
        grasp_file = Path(attempt['grasp_report'])
        validation_file = Path(attempt['validation'])
        grasp = StageReport.load(grasp_file, expect_stage='grasp')
        validation = StageReport.load(validation_file, expect_stage='graspgen_sim_motion_validation', require_completed=False)
        cloud = Path(grasp.data['input_pointcloud']['source_ply'])
        if file_sha256(cloud) != grasp.data['input_pointcloud']['sha256']:
            raise ValueError('Grasp cloud hash differs from evidence')
        points, _ = read_ply(cloud)
        batches.append((attempt, grasp, validation, points))
        source_files.extend([grasp_file, validation_file, cloud])
    motion_file = Path(preview.artifacts['video'])
    source_files.append(motion_file)
    for path in source_files:
        if not path.is_file():
            raise FileNotFoundError(path)
    output = Path(output).resolve() if output else run/'real_pipeline_evidence.mp4'
    if output.exists():
        raise FileExistsError(output)
    partial = output.with_name(output.stem+'.partial.mp4')
    writer = Writer(partial)
    try:
        writer.chapter('Istruzione e piano LLM')
        image = board('Dalla clip al deposito simulato', 'Nuova inferenza: LLM → SAM 3 → refine → nuvola → GraspGen → PyBullet')
        draw = ImageDraw.Draw(image)
        wrapped(draw, plan.data['instruction'], (40, 130), 64, 30)
        paste_fit(image, Image.open(capture.artifact('rgb_png')), (40, 270, 780, 650))
        wrapped(draw, f"Frame {capture.data['clip']['index']}\n{plan.data['planner_model']}\nTarget: {plan.data['target_instrument']}\n{plan.data['source_tray']} → {plan.data['destination_tray']}\nBackend: {plan.data['planner_backend']}", (820, 290), 28, 22)
        writer.frame(image, 6)
        image = board('Frame originale della clip', 'Rettangolo: ritaglio RGB-D realmente usato dalla pipeline')
        full_rgb = Image.open(capture.data['clip']['color']).convert('RGB')
        crop = capture.data['clip'].get('crop_xywh')
        if crop:
            x, y, w, h = crop
            ImageDraw.Draw(full_rgb).rectangle((x, y, x+w-1, y+h-1), outline='#77ffb1', width=5)
        paste_fit(image, full_rgb, (32, 110, 1248, 670))
        writer.frame(image, 5)
        prompt_pages(writer, 'Prompt esatto del planner LLM', run/'plan_prompt.json')
        image = board('Piano prodotto dall’LLM', 'Campi registrati in plan.json')
        wrapped(ImageDraw.Draw(image), json.dumps(plan.data, indent=2, ensure_ascii=False), (40, 120), 90, 23)
        writer.frame(image, 5)

        writer.chapter('SAM 3 e revisione LLM')
        image = board('SAM 3: istanza scelta nella clip', f"Prompt: {plan.data['target_instrument']}")
        paste_fit(image, Image.open(segment.artifact('overlay_png')), (32, 115, 900, 660))
        wrapped(ImageDraw.Draw(image), json.dumps(segment.data, ensure_ascii=False, indent=2)[:650], (920, 120), 25, 17)
        writer.frame(image, 6)
        for number in (1, 2):
            request_path = run/f'real_refine_prompt_{number:02d}.json'
            prompt_pages(writer, f'Prompt esatto refine / voto {number}', request_path)
            response_file = review.artifacts.get(f'response_{number:02d}_json')
            text = json.loads(Path(response_file).read_text())['raw_text'] if response_file else review.data['votes'][number-1]['raw_text']
            lines = []
            for raw in text.splitlines():
                lines.extend(textwrap.wrap(raw, width=42) or [''])
            for start in range(0, len(lines), 20):
                image = board(f'Immagine e risposta refine / voto {number}', 'Etichette originali del modello, prima della correzione geometrica')
                paste_fit(image, Image.open(run/f'real_refine_view_{number:02d}.png'), (32, 115, 710, 650))
                draw = ImageDraw.Draw(image)
                for row, line in enumerate(lines[start:start+20]):
                    draw.text((740, 120+27*row), line, fill=FG, font=font(20))
                writer.frame(image, 7)
        image = board('Zona di presa applicata', 'Blu: impugnatura / verde: presa / rosso: parte lavorante')
        paste_fit(image, Image.open(review.artifact('overlay_png')), (32, 115, 850, 650))
        wrapped(ImageDraw.Draw(image), f"Pixel SAM 3: {review.data['pixels_before']}\nPixel tenuti: {review.data['pixels_after']}\nIntervallo: [{review.data['applied_keep_from']}, {review.data['applied_keep_to']}]\nCorrezioni etichette: {review.data['fit']['mismatch']:.0%}\nLa nuvola di questa zona alimenta GraspGen.", (900, 140), 27, 22)
        writer.frame(image, 7)

        writer.chapter('Sequenza completa candidati GraspGen')
        candidate_timeline = []
        for attempt, grasp, validation, points in batches:
            candidates = sorted(grasp.data['candidates'], key=lambda c: -float(c['score']))
            project = candidate_projection(points, candidates)
            rejected = {r['server_index']: r for r in validation.data['attempts']}
            selected = validation.data.get('selected_server_index')
            for rank, candidate in enumerate(candidates, 1):
                idx = candidate['server_index']
                verdict = 'SCARTATO' if idx in rejected else 'SCELTO' if idx == selected else 'NON VERIFICATO'
                color = '#ff927c' if idx in rejected else '#6fe1ae' if idx == selected else '#8ca5c6'
                reason = rejected[idx]['reason'] if idx in rejected else ('Traiettoria ammessa in PyBullet' if idx == selected else 'La ricerca non ha valutato questa proposta')
                image = board(f"GraspGen / batch {attempt['batch']} / candidato {rank} di {len(candidates)}", 'Pose originali, ordinate per punteggio / le linee rappresentano la pinza nominale')
                draw = ImageDraw.Draw(image)
                for xy in project(points):
                    x, y = xy
                    draw.ellipse((x-2, y-2, x+2, y+2), fill='#d9e8ee')
                draw.line([tuple(x) for x in project(gripper_lines(candidate['T_base_gripper']))], fill=color, width=5)
                wrapped(draw, f"server_index: {idx}\nscore: {candidate['score']:.6f}\nPosizione in classifica: {rank}\n\n{verdict}\n\n{reason}", (845, 135), 35, 18, color)
                draw.text((40, 630), f'Nuvola reale: {len(points)} punti / proiezione 3D ortografica', fill=MUTED, font=font(18))
                candidate_timeline.append({'batch': attempt['batch'], 'rank': rank, 'server_index': idx,
                                           'score': candidate['score'], 'verdict': verdict,
                                           'reason': reason, 'video_start_s': writer.frames/FPS})
                writer.frame(image, 3.5 if idx == selected else .2)

        selected_attempt = next(a for a, _, _, _ in batches if a['batch'] == preview.data['selected_batch'])
        simulation_dir = Path(selected_attempt['validation']).parent
        transformed_file = simulation_dir/'transformed_grasp_report.json'
        transformed = json.loads(transformed_file.read_text())
        selected_pose = transformed['simulation_selected']
        original_pose = next(c for c in transformed['candidates'] if c['server_index'] == selected_pose['server_index'])
        sim_cloud = simulation_dir/'clip_cloud_in_simulation.ply'
        sim_points, _ = read_ply(sim_cloud)
        project = candidate_projection(sim_points, [original_pose, selected_pose])
        image = board('Presa ammessa e correzione geometrica', 'Blu: proposta GraspGen originale / verde: posa usata dal pianificatore')
        draw = ImageDraw.Draw(image)
        for x, y in project(sim_points):
            draw.ellipse((x-2, y-2, x+2, y+2), fill=FG)
        for pose, color in ((original_pose, '#88a9dd'), (selected_pose, '#6fe1ae')):
            draw.line([tuple(x) for x in project(gripper_lines(pose['T_base_gripper']))], fill=color, width=4)
        adjustment = selected_pose['geometric_refinement']
        wrapped(draw, f"server_index: {selected_pose['server_index']}\nCorrezione verticale: {adjustment['upward_m']*1000:.1f} mm\nCorrezione laterale: {adjustment['closing_axis_shift_m']*1000:.1f} mm\n\nPunteggio originale: {selected_pose['score']:.6f}\nLa posa corretta non è stata rivalutata dal modello.\n\nFrame: cella simulata nominale.", (845, 130), 31, 21)
        writer.frame(image, 6)
        source_files.extend([transformed_file, sim_cloud, simulation_dir/'clip_simulation_manifest.json',
                             simulation_dir/'clip_simulation_result.json', simulation_dir/'graspgen_sim_joint_path.npz'])

        writer.chapter('Movimento PyBullet registrato')
        probe = json.loads(subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0',
                           '-show_entries', 'stream=width,height,r_frame_rate,nb_frames', '-of', 'json', str(motion_file)]))['streams'][0]
        numerator, denominator = map(int, probe['r_frame_rate'].split('/'))
        source_fps = numerator / denominator
        if not math.isclose(source_fps, FPS, abs_tol=.01):
            raise ValueError(f'Unexpected motion fps {source_fps}; do not silently change motion speed')
        decoder = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-threads', '2', '-i', str(motion_file),
                                    '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
        width, height = probe['width'], probe['height']
        motion_frames = 0
        try:
            while True:
                data = decoder.stdout.read(width*height*3)
                if not data:
                    break
                if len(data) != width*height*3:
                    raise ValueError('Truncated motion frame')
                image = board('Esecuzione della traiettoria verificata in PyBullet', 'Stesso filmato della simulazione, velocità originale')
                paste_fit(image, Image.frombytes('RGB', (width, height), data), (24, 108, 954, 670))
                wrapped(ImageDraw.Draw(image), f"Batch scelto: {preview.data['selected_batch']}\nserver_index: {preview.data['selected_server_index']}\n\nKUKA iiwa 7\nRobotiq 2F-140\n\nOggetto: involucro convesso della nuvola visibile.\nTrasporto con vincolo ideale.", (970, 130), 23, 20)
                writer.frame(image)
                motion_frames += 1
                if motion_frames == 150:
                    image.save(output.with_suffix('.png'))
        finally:
            decoder.stdout.close()
            code = decoder.wait()
        if code:
            raise RuntimeError('Motion video decoding failed')
        if motion_frames == 0 or (str(probe.get('nb_frames', '')).isdigit() and motion_frames != int(probe['nb_frames'])):
            raise ValueError('Motion video frame count differs from source')
        image = board('Esito registrato', preview.data['simulation_status'])
        scale = capture.data['clip']['depth_scale_m_per_unit_assumed']
        wrapped(ImageDraw.Draw(image), f"Deposito completato in PyBullet.\nOggetto fermo sul vassoio: {preview.data.get('tool_settled_on_destination')}\n\nFrame della clip; posa del piano e collocazione in simulazione nominali.\nScala profondità assunta: {scale} m/unità; distorsione non corretta.\nGeometria convessa della zona visibile, non ricostruzione completa dello strumento.\nPresa con vincolo fisso ideale; contatto fisico non validato.\n\nReport, prompt completi e hash nella cartella della run.", (40, 130), 90, 25)
        writer.frame(image, 7)
    finally:
        writer.close()
    partial.replace(output)
    manifest = {'video': str(output), 'fps': FPS, 'frames': writer.frames, 'duration_s': writer.frames/FPS,
                'chapters': writer.chapters, 'candidate_timeline': candidate_timeline,
                'motion_frames': motion_frames,
                'source_files': [{'path': str(p), 'sha256': file_sha256(p)} for p in dict.fromkeys(source_files)],
                'motion_speed': 'unchanged', 'candidate_display': 'original proposals; nominal gripper lines',
                'hardware_motion_allowed': False, 'physical_grasp_validated': False}
    write_json(output.with_suffix('.json'), manifest)
    return output


def run(*, out_dir):
    import logging
    out = Path(out_dir).resolve()
    with stage_run('real_evidence_video', out/'real_evidence_video.json',
                   inputs={'preview': out/'real_simulation_preview.json'},
                   logger=logging.getLogger('real_evidence_video')) as report:
        try:
            video = render(out)
        except (OSError, RuntimeError, ValueError, KeyError) as exc:
            raise StageError('real_evidence_video', str(exc)) from exc
        report.artifacts.update(video=str(video), manifest=str(video.with_suffix('.json')))
        if video.with_suffix('.png').is_file():
            report.artifacts['poster_png'] = str(video.with_suffix('.png'))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--output', default=None)
    args = parser.parse_args()
    print(render(args.run_dir, args.output))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
