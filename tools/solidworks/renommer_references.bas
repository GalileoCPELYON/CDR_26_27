Attribute VB_Name = "renommer_references"
' Renomme les fichiers SolidWorks d'une zone du dépôt (mechanical ou CAO)
' d'après renommage_<zone>.tsv, rapatrie les pièces externes listées et
' réécrit les références des parents. Les deux zones sont traitées séparément.
'
' Utilisation : SolidWorks ouvert, AUCUN document ouvert.
'   Outils > Macro > Nouveau (enregistrer dans tools\solidworks\), importer ce
'   fichier (.bas) dans l'éditeur VBA, puis exécuter SimulerMechanical, lire le
'   journal, AppliquerMechanical, puis ReenregistrerMechanical (idem CAO).
'   Le journal est écrit dans tools\solidworks\renommage_<zone>.log.
Option Explicit

Dim ZONE As String           ' "mechanical" ou "CAO"
Dim SIMULATION As Boolean    ' True : rien n'est modifié, journal seulement

Dim swApp As Object, fso As Object
Dim repo As String, root As String, repoName As String
Dim mapNew As Object       ' LCase(ancien chemin) -> nouveau chemin
Dim byName As Object       ' LCase(nom de fichier) -> nouveau chemin ("" si ambigu)
Dim olds As Object         ' LCase(ancien interne) -> ancien (à supprimer)
Dim copies As Object       ' LCase(nouveau) -> source à copier
Dim casse As Object        ' renommages de casse seule (git mv)
Dim journal As String, nErreurs As Long

Sub SimulerMechanical()
    Executer "mechanical", True
End Sub

Sub AppliquerMechanical()
    Executer "mechanical", False
End Sub

Sub SimulerCAO()
    Executer "CAO", True
End Sub

Sub AppliquerCAO()
    Executer "CAO", False
End Sub

Sub ReenregistrerMechanical()
    Reenregistrer "mechanical"
End Sub

Sub ReenregistrerCAO()
    Reenregistrer "CAO"
End Sub

' Ouvre chaque assemblage de la zone, reconstruit, enregistre et ferme :
' met à jour la liste des composants stockée dans le fichier.
Private Sub Reenregistrer(z As String)
    Dim docs As Object, d, m As Object, er As Long, wa As Long, ok As Boolean
    ZONE = z: journal = "": nErreurs = 0
    Set swApp = Application.SldWorks
    Set fso = CreateObject("Scripting.FileSystemObject")
    Set olds = CreateObject("Scripting.Dictionary")
    Set copies = CreateObject("Scripting.Dictionary")
    repo = fso.GetParentFolderName(fso.GetParentFolderName(swApp.GetCurrentMacroPathFolder))
    root = repo & "\" & ZONE
    If swApp.GetDocumentCount() > 0 Then MsgBox "Fermer tous les documents SolidWorks avant de lancer la macro.": Exit Sub
    Ecrire "Réenregistrement : " & root
    Set docs = CreateObject("Scripting.Dictionary")
    ListerDocs root, docs
    For Each d In docs.Keys
        If LCase(fso.GetExtensionName(d)) = "sldasm" Then
            er = 0: wa = 0
            Set m = swApp.OpenDoc6(CStr(d), 2, 1, "", er, wa)
            If m Is Nothing Then
                Ecrire "ERREUR   ouverture " & Rel(CStr(d)) & " (code " & er & ")": nErreurs = nErreurs + 1
            Else
                If er <> 0 Or wa <> 0 Then Ecrire "ALERTE   " & Rel(CStr(d)) & " : erreurs=" & er & " avertissements=" & wa
                m.ForceRebuild3 False
                er = 0: wa = 0
                ok = m.Save3(1 + 4, er, wa)
                If ok Then Ecrire "ENREGISTRE " & Rel(CStr(d)) Else Ecrire "ERREUR   enregistrement " & Rel(CStr(d)) & " (code " & er & ")": nErreurs = nErreurs + 1
                swApp.CloseAllDocuments True
            End If
        End If
    Next
    EcrireFichier swApp.GetCurrentMacroPathFolder & "\reenregistrement_" & LCase(ZONE) & ".log"
    MsgBox "Réenregistrement terminé : " & nErreurs & " erreur(s)." & vbCrLf & "Journal : tools\solidworks\reenregistrement_" & LCase(ZONE) & ".log"
End Sub

Private Sub Executer(z As String, sim As Boolean)
    ZONE = z: SIMULATION = sim: journal = "": nErreurs = 0
    Set swApp = Application.SldWorks
    Set fso = CreateObject("Scripting.FileSystemObject")
    Set mapNew = CreateObject("Scripting.Dictionary")
    Set byName = CreateObject("Scripting.Dictionary")
    Set olds = CreateObject("Scripting.Dictionary")
    Set copies = CreateObject("Scripting.Dictionary")
    Set casse = CreateObject("Scripting.Dictionary")

    Dim here As String
    here = swApp.GetCurrentMacroPathFolder
    repo = fso.GetParentFolderName(fso.GetParentFolderName(here))
    repoName = fso.GetFileName(repo)
    root = repo & "\" & ZONE
    If Not fso.FolderExists(root) Then MsgBox "Dossier introuvable : " & root: Exit Sub
    If swApp.GetDocumentCount() > 0 Then MsgBox "Fermer tous les documents SolidWorks avant de lancer la macro.": Exit Sub

    Ecrire "Zone : " & root & IIf(SIMULATION, "   [SIMULATION]", "")
    If Not ChargerTable(here & "\renommage_" & LCase(ZONE) & ".tsv") Then GoTo fin
    IndexerExistants root
    Copier
    If nErreurs > 0 And Not SIMULATION Then Ecrire "Arrêt : erreurs pendant la copie, aucune référence modifiée.": GoTo fin
    Repointer
    If nErreurs = 0 And Not SIMULATION Then Supprimer
fin:
    EcrireFichier here & "\renommage_" & LCase(ZONE) & ".log"
    MsgBox IIf(SIMULATION, "Simulation terminée", "Terminé") & " : " & nErreurs & " erreur(s)." & vbCrLf & _
           "Journal : tools\solidworks\renommage_" & LCase(ZONE) & ".log"
End Sub

Private Function ChargerTable(chemin As String) As Boolean
    If Not fso.FileExists(chemin) Then Ecrire "ERREUR table absente : " & chemin: nErreurs = nErreurs + 1: Exit Function
    Dim st As Object, txt As String, lignes, l, c, ancien As String, nouveau As String, src As String
    Set st = CreateObject("ADODB.Stream")
    st.Type = 2: st.Charset = "utf-8": st.Open: st.LoadFromFile chemin
    txt = st.ReadText: st.Close
    lignes = Split(Replace(txt, vbCr, ""), vbLf)
    ' 1re passe : lignes dont la source existe (elles produisent un fichier)
    Dim passe As Integer
    For passe = 1 To 2
        For Each l In lignes
            If Len(Trim(l)) > 0 And Left(l, 1) <> "#" Then
                c = Split(l, vbTab)
                If UBound(c) < 1 Then Ecrire "ERREUR ligne invalide : " & l: nErreurs = nErreurs + 1: GoTo suivante
                ancien = Absolu(CStr(c(0)))
                nouveau = root & "\" & Replace(CStr(c(1)), "/", "\")
                If UBound(c) >= 2 Then src = Absolu(CStr(c(2))) Else src = ancien
                If passe = 1 And fso.FileExists(src) Then
                    If LCase(src) = LCase(nouveau) Then
                        If src <> nouveau Then casse(LCase(src)) = "git mv """ & Rel(src) & """ """ & Rel(nouveau) & """"
                    ElseIf fso.FileExists(nouveau) And Not EstInterne(src) Then
                        ' pièce externe déjà rapatriée : rien à copier
                    Else
                        If fso.FileExists(nouveau) Then Ecrire "ERREUR destination déjà présente : " & nouveau: nErreurs = nErreurs + 1
                        If copies.Exists(LCase(nouveau)) Then Ecrire "ERREUR deux sources pour : " & nouveau: nErreurs = nErreurs + 1
                        copies(LCase(nouveau)) = src
                        If EstDansDepot(ancien) Then olds(LCase(ancien)) = ancien   ' déplacé : l'original est supprimé
                    End If
                    Lier ancien, nouveau
                    If src <> ancien Then Lier src, nouveau
                ElseIf passe = 2 And Not fso.FileExists(src) Then
                    If copies.Exists(LCase(nouveau)) Or fso.FileExists(nouveau) Then
                        Lier ancien, nouveau            ' alias vers un fichier produit ailleurs
                    Else
                        Ecrire "MANQUANT source introuvable : " & src & "  (référence laissée telle quelle)"
                    End If
                End If
            End If
suivante:
        Next
    Next
    ChargerTable = True
End Function

Private Sub Lier(ancien As String, nouveau As String)
    mapNew(LCase(ancien)) = nouveau
    Dim n As String: n = LCase(fso.GetFileName(ancien))
    If byName.Exists(n) Then
        If LCase(byName(n)) <> LCase(nouveau) Then byName(n) = ""
    Else
        byName(n) = nouveau
    End If
End Sub

Private Sub IndexerExistants(dossier As String)
    Dim f, sd, n As String
    For Each f In fso.GetFolder(dossier).Files
        If EstDocSW(f.Name) And Not olds.Exists(LCase(f.Path)) Then
            n = LCase(f.Name)
            If Not mapNew.Exists(LCase(f.Path)) Then
                If byName.Exists(n) Then
                    If LCase(byName(n)) <> LCase(f.Path) Then byName(n) = ""
                Else
                    byName(n) = f.Path
                End If
            End If
        End If
    Next
    For Each sd In fso.GetFolder(dossier).SubFolders
        IndexerExistants sd.Path
    Next
End Sub

Private Sub Copier()
    Dim k
    For Each k In copies.Keys
        Ecrire "COPIE    " & copies(k) & "  ->  " & Rel(CheminNouveau(k))
        If Not SIMULATION Then
            On Error Resume Next
            CreerDossier fso.GetParentFolderName(CheminNouveau(k))
            fso.CopyFile copies(k), CheminNouveau(k), False
            If Err.Number <> 0 Then Ecrire "ERREUR copie : " & Err.Description: nErreurs = nErreurs + 1: Err.Clear
            On Error GoTo 0
        End If
    Next
End Sub

Private Function CheminNouveau(k) As String
    ' retrouve la casse exacte du nouveau chemin
    Dim v
    For Each v In mapNew.Items
        If LCase(v) = k Then CheminNouveau = v: Exit Function
    Next
    CheminNouveau = k
End Function

Private Sub Repointer()
    ' documents à traiter : (lecture, écriture)
    Dim docs As Object, k
    Set docs = CreateObject("Scripting.Dictionary")
    ListerDocs root, docs
    For Each k In copies.Keys
        If SIMULATION Then docs(CheminNouveau(k)) = copies(k) Else docs(CheminNouveau(k)) = CheminNouveau(k)
    Next
    Dim ecrit, lu As String, deps, i As Long, stocke As String, cible As String
    For Each ecrit In docs.Keys
        lu = docs(ecrit)
        If Not EstDocSW(CStr(ecrit)) Then GoTo docSuivant
        deps = swApp.GetDocumentDependencies2(lu, False, False, False)
        If IsArray(deps) Then
            For i = LBound(deps) To UBound(deps)
                stocke = CStr(deps(i))
                If InStr(stocke, "\") > 0 Then
                    cible = Resoudre(stocke)
                    If cible = "" Then
                        Ecrire "EXTERNE  " & Rel(CStr(ecrit)) & " : " & stocke & "  (non résolu)"
                    ElseIf LCase(cible) <> LCase(stocke) Then
                        Ecrire "REPOINTE " & Rel(CStr(ecrit)) & " : " & stocke & "  ->  " & Rel(cible)
                        If Not SIMULATION Then
                            If Not swApp.ReplaceReferencedDocument(CStr(ecrit), stocke, cible) Then
                                Ecrire "ERREUR   échec ReplaceReferencedDocument sur " & Rel(CStr(ecrit))
                                nErreurs = nErreurs + 1
                            End If
                        End If
                    End If
                End If
            Next
        End If
docSuivant:
    Next
End Sub

Private Sub ListerDocs(dossier As String, docs As Object)
    Dim f, sd
    For Each f In fso.GetFolder(dossier).Files
        If EstDocSW(f.Name) And Not olds.Exists(LCase(f.Path)) And Not copies.Exists(LCase(f.Path)) Then docs(f.Path) = f.Path
    Next
    For Each sd In fso.GetFolder(dossier).SubFolders
        ListerDocs sd.Path, docs
    Next
End Sub

Private Function Resoudre(stocke As String) As String
    Dim k As String, marque As String, p As Long, plein As String, n As String
    k = LCase(stocke)
    If mapNew.Exists(k) Then Resoudre = mapNew(k): Exit Function
    marque = "\" & LCase(repoName) & "\" & LCase(ZONE) & "\"
    p = InStr(k, marque)
    If p > 0 Then                                   ' chemin du dépôt, sur un autre poste
        plein = root & "\" & Mid(stocke, p + Len(marque))
        If mapNew.Exists(LCase(plein)) Then Resoudre = mapNew(LCase(plein)): Exit Function
        If fso.FileExists(plein) Then Resoudre = plein: Exit Function
    End If
    If InStr(k, "\solidworks data\") > 0 Then Resoudre = stocke: Exit Function   ' Toolbox
    n = LCase(fso.GetFileName(stocke))
    If byName.Exists(n) Then Resoudre = byName(n)
End Function

Private Sub Supprimer()
    Dim k, d As String
    For Each k In olds.Keys
        If fso.FileExists(olds(k)) And fso.FileExists(mapNew(k)) Then
            Ecrire "SUPPRIME " & Rel(CStr(olds(k)))
            fso.DeleteFile olds(k), True
            ' dossiers vidés hors de la zone (déplacement depuis une autre zone)
            d = fso.GetParentFolderName(olds(k))
            Do While Not EstInterne(d & "\x") And EstDansDepot(d & "\x") And LCase(d) <> LCase(repo) And fso.FolderExists(d)
                If fso.GetFolder(d).Files.Count > 0 Or fso.GetFolder(d).SubFolders.Count > 0 Then Exit Do
                Ecrire "SUPPRIME dossier vide " & Rel(d)
                fso.DeleteFolder d, True
                d = fso.GetParentFolderName(d)
            Loop
        End If
    Next
    SupprimerDossiersVides root
    For Each k In casse.Keys
        Ecrire "A FAIRE  " & casse(k)
    Next
End Sub

Private Sub SupprimerDossiersVides(dossier As String)
    Dim sd
    For Each sd In fso.GetFolder(dossier).SubFolders
        SupprimerDossiersVides sd.Path
    Next
    If dossier <> root Then
        If fso.GetFolder(dossier).Files.Count = 0 And fso.GetFolder(dossier).SubFolders.Count = 0 Then
            Ecrire "SUPPRIME dossier vide " & Rel(dossier)
            fso.DeleteFolder dossier, True
        End If
    End If
End Sub

Private Function Absolu(p As String) As String
    If Mid(p, 2, 1) = ":" Or Left(p, 2) = "\\" Then Absolu = p Else Absolu = fso.GetAbsolutePathName(root & "\" & Replace(p, "/", "\"))
End Function

Private Function EstDansDepot(p As String) As Boolean
    EstDansDepot = (LCase(Left(p, Len(repo) + 1)) = LCase(repo & "\"))
End Function

Private Function EstInterne(p As String) As Boolean
    EstInterne = (LCase(Left(p, Len(root) + 1)) = LCase(root & "\"))
End Function

Private Function EstDocSW(nom As String) As Boolean
    Dim e As String: e = LCase(fso.GetExtensionName(nom))
    EstDocSW = (e = "sldprt" Or e = "sldasm" Or e = "slddrw") And Left(nom, 2) <> "~$"
End Function

Private Function Rel(p As String) As String
    If LCase(Left(p, Len(repo) + 1)) = LCase(repo & "\") Then Rel = Mid(p, Len(repo) + 2) Else Rel = p
End Function

Private Sub CreerDossier(d As String)
    If fso.FolderExists(d) Then Exit Sub
    CreerDossier fso.GetParentFolderName(d)
    fso.CreateFolder d
End Sub

Private Sub Ecrire(s As String)
    journal = journal & s & vbCrLf
    If Left(s, 6) = "ERREUR" Then Debug.Print s
End Sub

Private Sub EcrireFichier(chemin As String)
    Dim st As Object
    Set st = CreateObject("ADODB.Stream")
    st.Type = 2: st.Charset = "utf-8": st.Open
    st.WriteText journal
    st.SaveToFile chemin, 2
    st.Close
End Sub
