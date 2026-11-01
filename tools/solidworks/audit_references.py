#!/usr/bin/env python3
"""Audit des références SolidWorks d'une zone du dépôt (mechanical ou CAO).

Lit, sans SolidWorks, la liste des composants (swXmlContents/COMPINSTANCETREE)
de chaque assemblage et signale :
  - EXTERNE  : composant hors de la zone (autre dossier, Téléchargements, OneDrive…) ;
               les composants virtuels 3D Interconnect (IC~~) et la Toolbox ne comptent pas
  - MANQUANT : composant dans la zone mais absent du disque
  - NOM      : fichier dont le nom n'est pas en minuscules/chiffres/_ ou contient cdr20xx

Usage : python3 tools/solidworks/audit_references.py mechanical|CAO
Code retour 1 si un problème est trouvé.
"""
import os, re, struct, sys, zlib

MARQUE = b'\x14\x00\x06\x00\x08\x00'
NOMS_TOLERES = {'ROBOT.SLDASM'}


def flux(chemin, voulu):
    data = open(chemin, 'rb').read()
    i = 0
    while (i := data.find(MARQUE, i)) >= 0:
        try:
            taille, _, lnom = struct.unpack_from('<III', data, i + 14)
            nom = data[i + 26:i + 26 + lnom]
            for k in range(8):
                n = bytes(((b << k) | (b >> (8 - k))) & 0xff for b in nom)
                if all(32 <= c < 127 for c in n):
                    break
            if n.decode() == voulu:
                debut = i + 26 + lnom
                return zlib.decompressobj(-15).decompress(data[debut:debut + taille])
        except (struct.error, zlib.error, UnicodeDecodeError):
            pass
        i += 6
    return None


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    zone = sys.argv[1]
    depot = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    racine = os.path.join(depot, zone)
    marque = re.compile(r'[\\/]' + re.escape(os.path.basename(depot)) + r'[\\/]' + re.escape(zone) + r'[\\/](.*)$', re.I)
    problemes = 0
    virtuels = 0
    for dossier, _, fichiers in sorted(os.walk(racine)):
        for f in sorted(fichiers):
            ext = os.path.splitext(f)[1].lower()
            if ext not in ('.sldprt', '.sldasm', '.slddrw', '.step', '.stp') or f.startswith('~$'):
                continue
            rel = os.path.relpath(os.path.join(dossier, f), racine).replace(os.sep, '/')
            tige = os.path.splitext(f)[0]
            if f not in NOMS_TOLERES and (not re.fullmatch(r'[a-z0-9_]+', tige) or re.search(r'cdr\s*20\d\d', tige, re.I)):
                print(f'NOM       {rel}')
                problemes += 1
            if ext != '.sldasm':
                continue
            xml = flux(os.path.join(dossier, f), 'swXmlContents/COMPINSTANCETREE')
            if xml is None:
                print(f'ILLISIBLE {rel}')
                problemes += 1
                continue
            for ref in re.findall(r'<swFile [^>]*?swPath="([^"]+)"', xml.decode('utf-8', 'replace'))[1:]:
                m = marque.search(ref)
                if not m:
                    if 'solidworks data' in ref.lower():
                        continue  # Toolbox
                    if re.search(r'[\\/][IV]C~~[\\/]', ref):
                        virtuels += 1  # composant virtuel (3D Interconnect), stocké dans le parent
                        continue
                    print(f'EXTERNE   {rel} -> {ref}')
                    problemes += 1
                elif not os.path.exists(os.path.join(racine, *re.split(r'[\\/]', m.group(1)))):
                    print(f'MANQUANT  {rel} -> {zone}/{m.group(1)}')
                    problemes += 1
    if virtuels:
        print(f'(info) {virtuels} référence(s) à des composants virtuels 3D Interconnect, stockés dans leur assemblage parent')
    print(f'{zone} : {problemes} problème(s)')
    sys.exit(1 if problemes else 0)


if __name__ == '__main__':
    main()
