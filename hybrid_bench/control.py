"""Loi de commande du banc P09 (reprise du script d'alignement OrthoAlign_REAL).

Le vecteur de pose est [X, Y, Z, Roll, Pitch, Yaw] (mm, degrés). Les repères
visuels (28 coordonnées : 2 fragments x 7 points x 2 vues) donnent l'erreur
pixel ; la matrice J identifiée au démarrage la convertit en correction.
"""
from __future__ import annotations

import random

import numpy as np

Z = np.zeros(6)
axes = [0, 1, 2, 4, 5]
BASE = np.array([3.5, 0, 0, 0, 0, 0])
H = np.array([1.7, 2.5, 1.8, 1.25, 1.5])


def single(i, x):
    q = Z.copy()
    q[i] = x
    return q


def auto():
    a = single(0, 5)
    return [a] + [v for i, x in [(2, 2.3), (1, 4), (3, 2), (4, 1.3), (5, 2)]
                  for v in (a + single(i, x), a)] + [Z]


def fracture(percent):
    return np.array([3.5, random.choice([-1, 1]) * random.uniform(6., 9.2),
                     random.choice([-1, 1]) * 1.8, 0,
                     random.choice([-1, 1]) * 1.35,
                     random.choice([-1, 1]) * 3.3]) * percent / 100.


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def vec(x):
    return (x[:, 1] - x[:, 0]).ravel()


def identify(pairs):
    A = np.stack([(vec(b) - vec(a)) / 2 for a, b in pairs], axis=1)
    sv = np.linalg.svd(A, compute_uv=False)
    if not np.isfinite(sv).all() or sv[-1] < 1.25 or sv[0] / sv[-1] > 55:
        raise ValueError('Axes mal identifiés, vérifier netteté et stabilité')
    return A / H


def correction(J, e):
    # Régularisation dans les unités des essais.
    A = J * H
    d = np.linalg.solve(A.T @ A + 1.5 * np.eye(5), -A.T @ e) * H
    fit = rms(e + J @ d)
    if fit > max(2.5, .45 * rms(e)):
        raise ValueError('Résidu hors modèle %.2f px' % fit)
    d *= min(.55, 1 / max(1e-8, max(abs(d) / [1.4, 2.5, 1.5, .65, 1.])))
    return np.insert(d, 3, 0.)


def valid(q):
    x, y, z, r, p, w = q
    return (np.isfinite(q).all() and -2 <= x <= 7
            and (x >= 0 or (abs(y) <= .65 and abs(z) <= .4 and abs(r) <= .01
                            and abs(p) <= .18 and abs(w) <= .4))
            and abs(y) <= 10 and abs(z) <= 10 and abs(r) <= 8.2
            and abs(p) <= 3.3 and abs(w) <= 3.3
            and 5 + x - .24 * (abs(p) + abs(w))
            - .91 * (abs(z) + 1.8 * abs(p) + .21 * abs(r)) >= 2)
